#!/usr/bin/python3.10
"""
91 v5 - G2 RIGHT O10 product grasp-pose range characterization (GDK 4.1.5).

Purpose
-------
Characterize a materially larger, staged four-PIP range in one guarded program.
The verified v3/v4 targets were too small to envelop the product, so v5 expands
free-space opening in 0.040-rad increments and then, with the product externally
supported, approaches a first grasp-pose candidate in small closing increments.

  captured baseline -> WIDE_OPEN_L1       (-0.040 rad, previously verified)
                    -> WIDE_OPEN_L2       (-0.080 rad)
                    -> WIDE_OPEN_L3       (-0.120 rad)
                    -> product checkpoint (supported, hands clear)
                    -> PREGRASP_WIDE      (-0.060 rad)
                    -> CONTACT_L1         (-0.020 rad)
                    -> CONTACT_L2         (+0.010 rad)
                    -> GRASP_CANDIDATE    (+0.040 rad)
                    -> RELEASE_L1         (-0.040 rad)
                    -> RELEASE_WIDE_L3    (-0.120 rad)
                    -> product removal checkpoint
                    -> RETURN_OPEN_L1     (-0.040 rad)
                    -> captured baseline restore

The product must remain supported by the table or a fixture.  There is no arm
motion, lift, transport, load/retention challenge, force inference, or production
grasp claim.  Thumb and finger-ABAD joints remain at immutable captured values;
their directions/ranges have not yet been verified for this product.

Launch and menu
---------------
Run directly, with no motion-enabling flag:
  /usr/bin/python3.10 91_g2_right_o10_product_grasp_pose_characterization_v5.py

  1  Current HOLD / live read-only comparison
  2  WIDE_OPEN_L1       four PIPs -0.040 rad
  3  WIDE_OPEN_L2       four PIPs -0.080 rad
  4  WIDE_OPEN_L3       four PIPs -0.120 rad
  P  Product positioned, supported, hands clear
  5  PREGRASP_WIDE      four PIPs -0.060 rad
  6  CONTACT_L1         four PIPs -0.020 rad
  7  CONTACT_L2         four PIPs +0.010 rad
  8  GRASP_CANDIDATE    four PIPs +0.040 rad
  9  RELEASE_L1         four PIPs -0.040 rad
  A  RELEASE_WIDE_L3    four PIPs -0.120 rad
  X  Product removed, hands clear
  B  RETURN_OPEN_L1     four PIPs -0.040 rad
  R  Restore immutable captured baseline
  S  Show summary
  0  Finish and write outputs

Nothing moves at startup and nothing advances automatically.  Every motion still
requires its distinct exact token, a final countdown, one non-retried
move_ee_pos() transmission, readback sampling, and an operator observation.

Safety properties
-----------------
* No --enable-motion flag: interactive motion is reachable only through the menu
  and the per-action exact confirmation token.
* Official GDK 4.1.5 right_tool 10-position payload, exact order, and limits.
* Source AST permits one explicit robot.move_ee_pos(payload) call site and no
  other motion/control API call.
* Complete hand-health, robot-stillness, collision, controller, target-limit,
  immutable-baseline, Fresh-State, payload, and post-command gates.
* All targets are immutable-baseline-relative; no relative command stacking.
* Only four PIP joints move; all six other O10 joints are held at captured values.
* Every ordinary pose step is <=0.080 rad.  Large release is split into two
  explicit 0.080-rad opening steps; return/restore is also staged.
* Product placement/removal checkpoints and release-before-removal interlocks.
* No automatic sequence, escalation, restore, hidden command retry, startup
  motion, servo-control stream, or control-mode change.
* BASELINE_RECOVERED requires all ten final joints within 0.010 rad of baseline.

Keep the emergency stop available.  Never place a hand between the product and
robot fingers.  On hard/unsafe contact, do not continue closing; use the guarded
release path only when the scene is safe.

Document truth source: GDK_SDK_4.1.5.md
SHA256: e952f9d0c383c468b7384c46274b12d3059827c2c95ecb0506082a48c49df90d
move_ee_pos() is non-blocking, cannot be used concurrently with servo control,
uses group left_tool/right_tool/dual_tool, requires nums == len(states), and
returns 0/GDKRes.kSuccess on acceptance.
"""

from __future__ import annotations

import argparse
import ast
import copy
import csv
import hashlib
import importlib
import math
import os
from pathlib import Path
import sys
import tempfile
import time
from dataclasses import dataclass, field
from datetime import datetime
from typing import Any, Dict, List, Mapping, Optional, Sequence, Set, Tuple

PROGRAM_NAME = "91 G2 RIGHT O10 PRODUCT GRASP-POSE RANGE CHARACTERIZATION v5"
FILE_STEM = "91_g2_right_o10_product_grasp_pose_characterization_v5"
SDK_DOCUMENT_NAME = "GDK_SDK_4.1.5.md"
SDK_DOCUMENT_SHA256 = "e952f9d0c383c468b7384c46274b12d3059827c2c95ecb0506082a48c49df90d"
EXPECTED_GROUP = "right_tool"
EXPECTED_COUNT = 10
REQUIRED_TARGET_LIMIT_MARGIN_RAD = 0.003
MAX_COMMANDS_PER_PROCESS = 11
DEFAULT_RETRIES = 10
DEFAULT_RETRY_INTERVAL_SECONDS = 0.5
DEFAULT_COUNTDOWN_SECONDS = 5
DEFAULT_MIN_SAMPLE_SECONDS = 1.25
DEFAULT_MAX_SAMPLE_SECONDS = 2.50
DEFAULT_SAMPLE_INTERVAL_SECONDS = 0.050
MIN_RESPONSE_SAMPLES = 12
MIN_COMPLETION_FRACTION = 0.20
TARGET_TOLERANCE_RAD = 0.0075
ONSET_FRACTION = 0.10
RISE_LOW_FRACTION = 0.10
RISE_HIGH_FRACTION = 0.90
SETTLE_BAND_RAD = 0.004
SETTLE_CONSECUTIVE_SAMPLES = 5
STEADY_STATE_WINDOW_SAMPLES = 5
MAX_INVALID_SAMPLE_RATIO = 0.20
MAX_SAMPLE_JUMP_RAD = 0.080
HARD_RESULT_STATES = frozenset({"API_FAIL", "DATA_FAIL", "HEALTH_FAIL"})
TARGET_FRESHNESS_TOLERANCE_RAD = 0.003
NON_TARGET_MONITOR_THRESHOLD_RAD = 0.003
# Fresh-gate boundary retained from 116: do not relax it with larger
# post-command whole-hand drift evidence, which is a different phenomenon.
NON_TARGET_EVIDENCE_MAX_RAD = 0.007839355469
NON_TARGET_HARD_STOP_RAD = 0.008
BASELINE_START_TOLERANCE_RAD = 0.010
RELEASE_START_TOLERANCE_RAD = 0.020
MAX_POSE_COMMAND_COMPONENT_RAD = 0.080
MAX_RESTORE_COMMAND_COMPONENT_RAD = 0.080
RESTORE_NOOP_TOLERANCE_RAD = 0.001
RESTORE_BASELINE_ACCEPT_TOLERANCE_RAD = 0.010
MAX_STILL_VELOCITY_RAD_S = 0.050
MAX_FRAME_LINEAR_VELOCITY_M_S = 0.020
MAX_FRAME_ANGULAR_VELOCITY_RAD_S = 0.050
MOTION_STATUS_SAMPLE_COUNT = 3
MOTION_STATUS_SAMPLE_INTERVAL_SECONDS = 0.10
MOTION_MODE_MAP = {0: "STOP", 1: "SERVO", 2: "PLANNING"}
CONTROL_MODE_MAP = {1: "JOINT_POSITION_PD_TRAJECTORY", 2: "CARTESIAN_IMPEDANCE", 3: "JOINT_IMPEDANCE"}
CONTROL_MODE_NOT_EXPOSED = "NOT_EXPOSED_BY_BINDING"
DEFAULT_GDK_ENV = Path.home() / ".cache/agibot/app/env.sh"
OFFICIAL_PYTHON = Path("/usr/bin/python3.10")
BOOTSTRAP_MARKER = "AGIBOT_GDK_ENV_RESTARTED_FOR_91_V5"

RIGHT_O10_CONTRACT: Tuple[Tuple[str, float, float], ...] = (
    ("idx71_hand_r_thumb_roll_joint", -0.029670597283903602, 1.1213740444063567),
    ("idx72_hand_r_thumb_abad_joint", -1.642354826126664, 0.04537856055185257),
    ("idx73_hand_r_thumb_mcp_joint", 0.0, 0.8415977653116657),
    ("idx76_hand_r_index_abad_joint", -0.16406094968746698, 0.0),
    ("idx77_hand_r_index_pip_joint", 0.0, 1.4835298641951802),
    ("idx79_hand_r_middle_pip_joint", 0.0, 1.4835298641951802),
    ("idx81_hand_r_ring_abad_joint", 0.0, 0.16929693744344995),
    ("idx82_hand_r_ring_pip_joint", 0.0, 1.4835298641951802),
    ("idx84_hand_r_pinky_abad_joint", 0.0, 0.1850049007113989),
    ("idx85_hand_r_pinky_pip_joint", 0.0, 1.4835298641951802),
)
EXPECTED_NAMES: Tuple[str, ...] = tuple(row[0] for row in RIGHT_O10_CONTRACT)
LIMITS: Dict[str, Tuple[float, float]] = {name: (lo, hi) for name, lo, hi in RIGHT_O10_CONTRACT}
READ_ONLY_ROBOT_METHODS = frozenset({"get_end_state", "get_motion_control_status"})
CONTROL_METHODS = frozenset({
    "move_ee_pos", "move_end_effector_joint", "joint_control_request",
    "joint_servo_control", "arm_joint_servo_control", "end_effector_pose_control",
    "move_arm", "move_joints", "move_joint", "move_pose", "set_control_mode",
    "switch_end_pose_control_frame", "stop_motion", "emergency_stop",
})
NO_DEFAULT = object()
MISSING = object()

@dataclass(frozen=True)
class Action:
    key: str
    action_id: str
    label: str
    offsets_rad: Tuple[float, ...]
    controlled_indices: Tuple[int, ...]
    is_restore: bool
    token: str


def _offset_vector(changes: Mapping[int, float]) -> Tuple[float, ...]:
    values = [0.0] * EXPECTED_COUNT
    for index, value in changes.items():
        values[int(index)] = float(value)
    return tuple(values)


def _action(key: str, action_id: str, label: str,
            changes: Mapping[int, float], is_restore: bool=False) -> Action:
    offsets = _offset_vector(changes)
    controlled = tuple(range(EXPECTED_COUNT)) if is_restore else tuple(
        index for index, value in enumerate(offsets) if value != 0.0
    )
    return Action(key, action_id, label, offsets, controlled, is_restore,
                  f"EXECUTE_91_{action_id}")


# v3/v4 real-robot evidence verified the -0.040 OPEN direction and the
# baseline-return path.  v5 expands only the four PIPs.  Thumb/ABAD joints stay
# fixed because their product-grasp directions and useful ranges are unverified.
PIP_INDICES: Tuple[int, ...] = (4, 5, 7, 9)
ACTIONS: Tuple[Action, ...] = (
    _action("2", "WIDE_OPEN_L1",
            "Verified four-PIP OPEN L1: indices 4/5/7/9 each -0.040 rad from baseline",
            {4:-0.040, 5:-0.040, 7:-0.040, 9:-0.040}),
    _action("3", "WIDE_OPEN_L2",
            "Four-PIP WIDE OPEN L2: indices 4/5/7/9 each -0.080 rad from baseline",
            {4:-0.080, 5:-0.080, 7:-0.080, 9:-0.080}),
    _action("4", "WIDE_OPEN_L3",
            "Four-PIP WIDE OPEN L3: indices 4/5/7/9 each -0.120 rad from baseline",
            {4:-0.120, 5:-0.120, 7:-0.120, 9:-0.120}),
    _action("5", "PRODUCT_PREGRASP_WIDE",
            "Supported-product PREGRASP: indices 4/5/7/9 each -0.060 rad from baseline",
            {4:-0.060, 5:-0.060, 7:-0.060, 9:-0.060}),
    _action("6", "PRODUCT_CONTACT_L1",
            "Supported-product CONTACT L1: indices 4/5/7/9 each -0.020 rad from baseline",
            {4:-0.020, 5:-0.020, 7:-0.020, 9:-0.020}),
    _action("7", "PRODUCT_CONTACT_L2",
            "Supported-product CONTACT L2: indices 4/5/7/9 each +0.010 rad from baseline",
            {4:+0.010, 5:+0.010, 7:+0.010, 9:+0.010}),
    _action("8", "PRODUCT_GRASP_CANDIDATE",
            "First supported-product GRASP candidate: indices 4/5/7/9 each +0.040 rad from baseline",
            {4:+0.040, 5:+0.040, 7:+0.040, 9:+0.040}),
    _action("9", "PRODUCT_RELEASE_L1",
            "Guarded release stage 1: return indices 4/5/7/9 to -0.040 rad",
            {4:-0.040, 5:-0.040, 7:-0.040, 9:-0.040}),
    _action("A", "PRODUCT_RELEASE_WIDE_L3",
            "Guarded release stage 2: open indices 4/5/7/9 to -0.120 rad",
            {4:-0.120, 5:-0.120, 7:-0.120, 9:-0.120}),
    _action("B", "RETURN_TO_VERIFIED_OPEN_L1",
            "After product removal, return indices 4/5/7/9 to verified OPEN L1 -0.040 rad",
            {4:-0.040, 5:-0.040, 7:-0.040, 9:-0.040}),
    _action("R", "RESTORE_CAPTURED_BASELINE", "Restore immutable captured baseline",
            {}, is_restore=True),
)
ACTION_BY_SELECTION: Dict[str, Action] = {action.key: action for action in ACTIONS}
EXPERIMENTAL_ACTIONS: Tuple[Action, ...] = tuple(a for a in ACTIONS if not a.is_restore)
RESTORE_ACTION: Action = ACTION_BY_SELECTION["R"]
ZERO_OFFSETS: Tuple[float, ...] = (0.0,) * EXPECTED_COUNT
ACTION_ALLOWED_START_OFFSETS_RAD: Dict[str, Tuple[Tuple[float, ...], ...]] = {
    "2": (ZERO_OFFSETS,),
    "3": (ACTION_BY_SELECTION["2"].offsets_rad,),
    "4": (ACTION_BY_SELECTION["3"].offsets_rad,),
    "5": (ACTION_BY_SELECTION["4"].offsets_rad,),
    "6": (ACTION_BY_SELECTION["5"].offsets_rad,),
    "7": (ACTION_BY_SELECTION["6"].offsets_rad,),
    "8": (ACTION_BY_SELECTION["7"].offsets_rad,),
    # Release L1 must be reachable after any supported-product closing stage.
    "9": tuple(ACTION_BY_SELECTION[key].offsets_rad for key in ("4", "5", "6", "7", "8")),
    "A": (ACTION_BY_SELECTION["9"].offsets_rad,),
    "B": (ACTION_BY_SELECTION["A"].offsets_rad,),
}
ACTION_START_TOLERANCE_RAD: Dict[str, float] = {
    key: (RELEASE_START_TOLERANCE_RAD if key in ("9", "A", "B") else BASELINE_START_TOLERANCE_RAD)
    for key in ACTION_ALLOWED_START_OFFSETS_RAD
}

@dataclass
class Check:
    name: str
    passed: bool
    detail: str

@dataclass
class Snapshot:
    names: List[str]
    raw_names: List[Any]
    positions: List[float]
    velocities: List[float]
    controlled: bool
    end_type: Any
    raw_states: List[Any]

@dataclass
class GateResult:
    checks: List[Check] = field(default_factory=list)
    warnings: List[str] = field(default_factory=list)
    def add(self, name: str, passed: bool, detail: str) -> None:
        self.checks.append(Check(name, bool(passed), detail))
    @property
    def passed(self) -> bool:
        return bool(self.checks) and all(item.passed for item in self.checks)

@dataclass
class ResponseSample:
    elapsed_seconds: float
    positions: List[float]
    velocities: List[float]
    target_errors: List[float]
    valid: bool
    note: str = ""

@dataclass
class JointMetric:
    joint_index: int
    joint_name: str
    initial_position: float
    target_position: float
    command_delta: float
    final_position: float
    observed_delta: float
    completion_fraction: float
    final_abs_error: float
    steady_state_error: float
    peak_progress_fraction: float
    overshoot_rad: float
    onset_latency_seconds: Optional[float]
    rise_time_10_90_seconds: Optional[float]
    settling_time_seconds: Optional[float]
    max_abs_velocity: float

@dataclass
class ActionMetrics:
    action_id: str
    label: str
    controlled_indices: Tuple[int, ...]
    total_samples: int
    valid_samples: int
    invalid_samples: int
    invalid_ratio: float
    duration_seconds: float
    max_non_target_drift_rad: float
    response_observed: bool
    settled: bool
    result: str
    detail: str
    joints: List[JointMetric]

@dataclass(frozen=True)
class FreshDriftAssessment:
    target_max_drift_rad: float
    target_max_joint_index: Optional[int]
    non_target_max_drift_rad: float
    non_target_max_joint_index: Optional[int]

@dataclass
class ActionRecord:
    sequence: int
    action: Action
    transmitted: bool = False
    api_accepted: bool = False
    metrics: Optional[ActionMetrics] = None
    samples: List[ResponseSample] = field(default_factory=list)
    initial_positions: List[float] = field(default_factory=list)
    target_positions: List[float] = field(default_factory=list)
    fresh_target_max_drift_rad: Optional[float] = None
    fresh_target_max_joint_index: Optional[int] = None
    fresh_non_target_max_drift_rad: Optional[float] = None
    fresh_non_target_max_joint_index: Optional[int] = None
    gate_disposition: str = "NOT_EVALUATED"
    result: str = "NOT_RUN"
    detail: str = ""
    operator_visibility: str = "NOT_RECORDED"
    restore_max_baseline_error_rad: Optional[float] = None

class Reporter:
    def __init__(self) -> None:
        self.lines: List[str] = []
    def emit(self, text: str = "") -> None:
        value = str(text)
        print(value, flush=True)
        self.lines.append(value)
    def section(self, title: str) -> None:
        self.emit("=" * 112)
        self.emit(title)
        self.emit("=" * 112)
    def write(self, path: Path) -> None:
        path.write_text("\n".join(self.lines) + "\n", encoding="utf-8")

class SourceAudit(ast.NodeVisitor):
    """Require one explicit move call site and reject all other control calls."""
    def __init__(self) -> None:
        self.control_calls: List[Tuple[int, str]] = []
        self.robot_calls: List[Tuple[int, str]] = []
        self.literal_getattr_controls: List[Tuple[int, str]] = []
        self.dynamic_robot_dispatch: List[int] = []
    @staticmethod
    def call_name(func: ast.AST) -> Optional[str]:
        if isinstance(func, ast.Name): return func.id
        if isinstance(func, ast.Attribute): return func.attr
        return None
    def visit_Call(self, node: ast.Call) -> Any:
        name = self.call_name(node.func)
        if name in CONTROL_METHODS:
            self.control_calls.append((node.lineno, str(name)))
        if isinstance(node.func, ast.Attribute):
            base = node.func.value
            if isinstance(base, ast.Name) and base.id == "robot":
                self.robot_calls.append((node.lineno, node.func.attr))
        if isinstance(node.func, ast.Name) and node.func.id == "getattr" and len(node.args) >= 2:
            owner, literal = node.args[0], node.args[1]
            if isinstance(literal, ast.Constant) and isinstance(literal.value, str):
                if literal.value in CONTROL_METHODS:
                    self.literal_getattr_controls.append((node.lineno, literal.value))
            elif isinstance(owner, ast.Name) and owner.id == "robot":
                self.dynamic_robot_dispatch.append(node.lineno)
        self.generic_visit(node)

def audit_source(path: Path) -> Tuple[bool, List[str], str]:
    try:
        data = path.read_bytes(); source = data.decode("utf-8"); tree = ast.parse(source, filename=str(path))
    except Exception as exc:
        return False, [f"source parse failed: {type(exc).__name__}: {exc}"], ""
    visitor = SourceAudit(); visitor.visit(tree); errors: List[str] = []
    expected = [(line, name) for line, name in visitor.control_calls if name == "move_ee_pos"]
    unexpected = [(line, name) for line, name in visitor.control_calls if name != "move_ee_pos"]
    if len(expected) != 1: errors.append(f"expected exactly one direct move_ee_pos call site, found {len(expected)}: {expected}")
    if unexpected: errors.append(f"unexpected control calls: {unexpected}")
    if visitor.literal_getattr_controls: errors.append(f"literal getattr control paths: {visitor.literal_getattr_controls}")
    if visitor.dynamic_robot_dispatch: errors.append(f"dynamic getattr(robot, ...) paths forbidden: {visitor.dynamic_robot_dispatch}")
    allowed = READ_ONLY_ROBOT_METHODS | {"move_ee_pos"}
    invalid = [item for item in visitor.robot_calls if item[1] not in allowed]
    if invalid: errors.append(f"Robot calls outside allowlist: {invalid}")
    if expected and visitor.robot_calls.count(expected[0]) != 1:
        errors.append("move_ee_pos is not one explicit robot.move_ee_pos call")
    return not errors, errors, hashlib.sha256(data).hexdigest()


def read_field(obj: Any, name: str, default: Any = NO_DEFAULT) -> Any:
    if isinstance(obj, Mapping):
        if name in obj:
            return obj[name]
    else:
        try:
            return getattr(obj, name)
        except (AttributeError, TypeError):
            pass
    if default is NO_DEFAULT:
        raise KeyError(f"missing required field: {name}")
    return default


def short_exception(exc: BaseException) -> str:
    return f"{type(exc).__name__}: {exc}"


def type_name(value: Any) -> str:
    cls = type(value)
    return f"{cls.__module__}.{cls.__name__}"


def finite_float(value: Any) -> Tuple[bool, Optional[float]]:
    if isinstance(value, bool):
        return False, None
    try:
        converted = float(value)
    except (TypeError, ValueError, OverflowError):
        return False, None
    return math.isfinite(converted), converted


def finite_vector(
    value: Any,
    label: str,
    expected_count: int = 3,
) -> Tuple[List[float], str]:
    """Read a 3-vector from pybind x/y/z attributes or a normal iterable.

    The current GDK Python binding exposes Vector3 as a non-iterable pybind
    object. Prefer explicit x/y/z attribute reads. Iterable handling remains a
    compatibility fallback for mocks and binding variants. Return the actual
    runtime type and access path for evidence in the Dry Run report.
    """
    if isinstance(value, (str, bytes, bytearray)):
        raise TypeError(f"{label} is text/bytes, not a numeric vector")

    runtime_type = type_name(value)
    xyz_presence = [hasattr(value, axis) for axis in ("x", "y", "z")]
    if any(xyz_presence):
        if not all(xyz_presence):
            raise TypeError(
                f"{label} type={runtime_type} has incomplete x/y/z attributes"
            )
        converted = [
            read_field(value, "x"),
            read_field(value, "y"),
            read_field(value, "z"),
        ]
        access_path = "attributes:x/y/z"
    else:
        try:
            converted = list(value)
        except TypeError as exc:
            raise TypeError(
                f"{label} type={runtime_type} is neither x/y/z-addressable nor iterable"
            ) from exc
        access_path = "iterable-fallback"

    if len(converted) != expected_count:
        raise ValueError(
            f"{label} type={runtime_type} count={len(converted)}, expected={expected_count}"
        )
    result: List[float] = []
    for index, item in enumerate(converted):
        ok, numeric = finite_float(item)
        if not ok or numeric is None:
            raise ValueError(f"{label}[{index}] is not finite: {item!r}")
        result.append(numeric)
    return result, f"{label}:type={runtime_type},access={access_path}"


def extract_twist_components(
    status: Any,
) -> Tuple[List[str], List[Tuple[List[float], List[float]]], List[str]]:
    """Read nested pybind Twist objects with explicit runtime type evidence."""
    frame_names = list(read_field(status, "frame_names"))
    twists = list(read_field(status, "twists"))
    if not frame_names:
        raise ValueError("frame_names is empty; robot physical stillness is unverified")
    if len(twists) != len(frame_names):
        raise ValueError(
            f"twists count={len(twists)} does not match frame_names count={len(frame_names)}"
        )
    if not all(isinstance(name, str) and name for name in frame_names):
        raise ValueError(f"invalid frame_names: {frame_names!r}")

    components: List[Tuple[List[float], List[float]]] = []
    type_evidence: List[str] = []
    for index, twist in enumerate(twists):
        twist_type = type_name(twist)
        linear, linear_evidence = finite_vector(
            read_field(twist, "linear"), f"twists[{index}].linear"
        )
        angular, angular_evidence = finite_vector(
            read_field(twist, "angular"), f"twists[{index}].angular"
        )
        components.append((linear, angular))
        type_evidence.append(
            f"twists[{index}]:type={twist_type}; {linear_evidence}; {angular_evidence}"
        )
    return frame_names, components, type_evidence


def result_is_success(gdk_module: Any, value: Any) -> bool:
    try:
        if value == gdk_module.GDKRes.kSuccess:
            return True
    except Exception:
        pass
    try:
        return int(value) == 0
    except Exception:
        return False


def import_gdk_or_restart(args: argparse.Namespace, reporter: Reporter) -> Any:
    env_script = Path(args.gdk_env).expanduser().resolve()
    official_python = OFFICIAL_PYTHON.resolve()
    bootstrapped = os.environ.get(BOOTSTRAP_MARKER) == "1"

    # A normal PyCharm Run starts without the official env.sh environment. On
    # the first pass, always restart through env.sh and the fixed system Python.
    # This makes the Run button sufficient; no PyCharm Run Configuration
    # arguments, terminal sourcing, virtualenv, or shell wrapper is required.
    if not args.skip_env_bootstrap and not bootstrapped:
        if not env_script.is_file():
            raise RuntimeError(f"Official GDK env script was not found: {env_script}")
        if not OFFICIAL_PYTHON.is_file():
            raise RuntimeError(f"Required Python interpreter was not found: {OFFICIAL_PYTHON}")
        reporter.emit(
            f"[ENV] Restarting once with {OFFICIAL_PYTHON} and official {env_script} ..."
        )
        # env.sh may interpret its first positional argument as the GDK app root.
        # Source it inside a no-argument shell function, while preserving the
        # Python restart command in an array. This prevents env.sh itself from
        # being received as $1 and incorrectly becoming .../env.sh/lib.
        command = (
            '_g2_env_script="$1"; shift; '
            '_g2_restart_argv=("$@"); '
            '_g2_source_env_without_args() { source "$_g2_env_script"; }; '
            '_g2_source_env_without_args && '
            f'export {BOOTSTRAP_MARKER}=1 && '
            'exec "${_g2_restart_argv[@]}"'
        )
        argv = [
            "/bin/bash",
            "-lc",
            command,
            "91-bootstrap",
            str(env_script),
            str(OFFICIAL_PYTHON),
            str(Path(__file__).resolve()),
            *sys.argv[1:],
        ]
        sys.stdout.flush()
        sys.stderr.flush()
        os.execv("/bin/bash", argv)
        raise AssertionError("os.execv returned unexpectedly")

    if not args.skip_env_bootstrap and Path(sys.executable).resolve() != official_python:
        raise RuntimeError(
            f"Interpreter mismatch after bootstrap: actual={Path(sys.executable).resolve()}, "
            f"required={official_python}"
        )

    try:
        return importlib.import_module("agibot_gdk")
    except Exception as first_exc:
        raise RuntimeError(
            "Unable to import agibot_gdk after official env bootstrap: "
            + short_exception(first_exc)
        ) from first_exc


def get_end_state_with_retry(
    robot: Any,
    retries: int,
    interval: float,
    reporter: Optional[Reporter] = None,
    label: str = "read",
) -> Tuple[Any, int]:
    last_error: Optional[str] = None
    for attempt in range(1, retries + 1):
        try:
            value = robot.get_end_state()
            right = read_field(value, "right_end_state")
            names = list(read_field(right, "names"))
            states = list(read_field(right, "end_states"))
            if not names or not states:
                raise RuntimeError(
                    f"right state not populated (names={len(names)}, states={len(states)})"
                )
            if reporter:
                reporter.emit(
                    f"{label} attempt {attempt}/{retries}: PASS "
                    f"({len(names)} names, {len(states)} states)"
                )
            return value, attempt
        except Exception as exc:
            last_error = short_exception(exc)
            if reporter:
                reporter.emit(f"{label} attempt {attempt}/{retries}: no state ({last_error})")
            if attempt < retries and interval > 0:
                time.sleep(interval)
    raise RuntimeError(f"get_end_state failed after {retries} attempts: {last_error}")


def extract_snapshot(end_state: Any, gates: GateResult, prefix: str) -> Optional[Snapshot]:
    try:
        right = read_field(end_state, "right_end_state")
        raw_names = list(read_field(right, "names"))
        states = list(read_field(right, "end_states"))
        controlled = read_field(right, "controlled")
        end_type = read_field(right, "type", None)
    except Exception as exc:
        gates.add(f"{prefix} right state structure", False, short_exception(exc))
        return None

    names_are_strings = all(isinstance(name, str) for name in raw_names)
    names = [name.strip() if isinstance(name, str) else f"<NON_STRING_{index}>"
             for index, name in enumerate(raw_names)]
    normalized_nonempty = all(bool(name) for name in names)
    normalized_unique = len(set(names)) == len(names)
    whitespace_changed = names_are_strings and any(raw != normalized for raw, normalized in zip(raw_names, names))

    gates.add(f"{prefix} controlled", controlled is True, f"controlled={controlled!r}")
    gates.add(f"{prefix} name count", len(names) == EXPECTED_COUNT, f"actual={len(names)}")
    gates.add(f"{prefix} state count", len(states) == EXPECTED_COUNT, f"actual={len(states)}")
    gates.add(
        f"{prefix} exact SDK joint order",
        tuple(names) == EXPECTED_NAMES,
        "exact" if tuple(names) == EXPECTED_NAMES else f"actual={names!r}",
    )
    gates.add(f"{prefix} raw names are strings", names_are_strings, repr(raw_names))
    gates.add(f"{prefix} normalized names non-empty", normalized_nonempty, repr(names))
    gates.add(
        f"{prefix} edge whitespace normalized only",
        names_are_strings and normalized_nonempty and normalized_unique,
        ("normalized raw edge whitespace: " + repr(raw_names)) if whitespace_changed else "no edge whitespace",
    )
    gates.add(
        f"{prefix} no left-hand mix",
        all("_hand_l_" not in name for name in names),
        "right-only",
    )
    gates.add(f"{prefix} unique normalized names", normalized_unique, f"unique={len(set(names))}")

    positions: List[float] = []
    velocities: List[float] = []
    field_errors: List[str] = []
    health_ok = True
    for index, state in enumerate(states):
        name = names[index] if index < len(names) else f"index_{index}"
        try:
            valid, position = finite_float(read_field(state, "position"))
            if not valid or position is None:
                raise ValueError("position is not finite")
            positions.append(position)
        except Exception as exc:
            field_errors.append(f"{name}.position: {short_exception(exc)}")
        try:
            valid, velocity = finite_float(read_field(state, "velocity"))
            if not valid or velocity is None:
                raise ValueError("velocity is not finite")
            velocities.append(velocity)
        except Exception as exc:
            field_errors.append(f"{name}.velocity: {short_exception(exc)}")

        enable = read_field(state, "enable", MISSING)
        err_code = read_field(state, "err_code", MISSING)
        if enable is MISSING:
            health_ok = False
            field_errors.append(f"{name}.enable missing")
        elif enable is not True:
            health_ok = False
            field_errors.append(f"{name}.enable={enable!r}")
        if err_code is MISSING:
            health_ok = False
            field_errors.append(f"{name}.err_code missing")
        else:
            try:
                if int(err_code) != 0:
                    health_ok = False
                    field_errors.append(f"{name}.err_code={err_code!r}")
            except Exception:
                health_ok = False
                field_errors.append(f"{name}.err_code={err_code!r}")

    gates.add(
        f"{prefix} finite positions/velocities",
        len(positions) == EXPECTED_COUNT and len(velocities) == EXPECTED_COUNT,
        "10 finite positions + 10 finite velocities" if not field_errors else "; ".join(field_errors),
    )
    gates.add(
        f"{prefix} all joints enabled and error-free",
        health_ok,
        "enable=True and err_code=0 for all 10" if health_ok else "; ".join(field_errors),
    )

    still = len(velocities) == EXPECTED_COUNT and all(
        abs(value) <= MAX_STILL_VELOCITY_RAD_S for value in velocities
    )
    gates.add(
        f"{prefix} hand is still",
        still,
        f"max_abs_velocity={max((abs(v) for v in velocities), default=math.inf):.6f} rad/s; "
        f"limit={MAX_STILL_VELOCITY_RAD_S:.6f}",
    )

    limits_ok = len(positions) == EXPECTED_COUNT and tuple(names) == EXPECTED_NAMES
    limit_failures: List[str] = []
    if limits_ok:
        for index, (name, position) in enumerate(zip(names, positions)):
            minimum, maximum = LIMITS[name]
            if not (minimum <= position <= maximum):
                limits_ok = False
                limit_failures.append(
                    f"[{index}] {name}={position:.12f} outside [{minimum:.12f}, {maximum:.12f}]"
                )
    gates.add(
        f"{prefix} current positions within SDK limits",
        limits_ok,
        "all within limits" if limits_ok else "; ".join(limit_failures) or "shape/order prerequisite failed",
    )

    if len(positions) != EXPECTED_COUNT or len(velocities) != EXPECTED_COUNT:
        return None
    return Snapshot(
        names=names,
        raw_names=raw_names,
        positions=positions,
        velocities=velocities,
        controlled=controlled is True,
        end_type=end_type,
        raw_states=states,
    )


def validate_motion_status(robot: Any, gates: GateResult, prefix: str) -> Any:
    """Validate the 91 mode/control-mode and physical-stillness contract.

    GDK 4.1.5 labels mode=1 as SERVO. On this G2, that is the stable normal
    controller state while the robot and O10 are physically still. It is not,
    by itself, evidence that a JointServoControl stream is active. Concurrency
    is instead excluded by this program's AST allow-list: the only control call
    is one explicit move_ee_pos(payload); no joint_servo_control call exists.

    The gate requires stable mode=1, finite and still documented frame twists,
    error_code=0, empty collision lists, and a readable/stable control_mode whose
    value is one of the modes documented by GDK 4.1.5. The value is informational:
    91 does not require control_mode=1 and never calls set_control_mode(). A
    missing or undocumented control_mode fails closed. mode=2, undocumented motion
    modes, non-still frames, errors, and collisions are blocked. Right O10 physical
    stillness is validated separately.
    """
    statuses: List[Any] = []
    records: List[
        Tuple[
            Optional[int],
            int,
            int,
            str,
            List[Any],
            List[Any],
            List[str],
            List[Tuple[List[float], List[float]]],
            List[str],
        ]
    ] = []
    for sample_index in range(1, MOTION_STATUS_SAMPLE_COUNT + 1):
        try:
            status = robot.get_motion_control_status()
            mode = int(read_field(status, "mode"))
            control_mode_raw = read_field(status, "control_mode", MISSING)
            control_mode = (
                None if control_mode_raw is MISSING else int(control_mode_raw)
            )
            error_code = int(read_field(status, "error_code"))
            error_msg = str(read_field(status, "error_msg", ""))
            collision_1 = list(read_field(status, "collision_pairs_1", []))
            collision_2 = list(read_field(status, "collision_pairs_2", []))
            frame_names, twist_components, twist_type_evidence = (
                extract_twist_components(status)
            )
        except Exception as exc:
            gates.add(
                f"{prefix} motion status sample {sample_index:02d} readable",
                False,
                short_exception(exc),
            )
            return None
        statuses.append(status)
        records.append(
            (
                mode,
                control_mode,
                error_code,
                error_msg,
                collision_1,
                collision_2,
                frame_names,
                twist_components,
                twist_type_evidence,
            )
        )
        max_linear = max(
            (abs(value) for linear, _ in twist_components for value in linear),
            default=math.inf,
        )
        max_angular = max(
            (abs(value) for _, angular in twist_components for value in angular),
            default=math.inf,
        )
        gates.add(
            f"{prefix} motion status sample {sample_index:02d} readable",
            True,
            f"type={type_name(status)}, mode={mode}({MOTION_MODE_MAP.get(mode, 'UNDOCUMENTED')}), "
            f"control_mode="
            f"{CONTROL_MODE_NOT_EXPOSED if control_mode is None else control_mode}, "
            f"control_mode_label="
            f"{CONTROL_MODE_NOT_EXPOSED if control_mode is None else CONTROL_MODE_MAP.get(control_mode, 'UNDOCUMENTED')}, "
            f"frames={len(frame_names)}, max_linear={max_linear:.6f} m/s, "
            f"max_angular={max_angular:.6f} rad/s, "
            f"twist_types={twist_type_evidence!r}",
        )
        if sample_index < MOTION_STATUS_SAMPLE_COUNT:
            time.sleep(MOTION_STATUS_SAMPLE_INTERVAL_SECONDS)

    modes = [item[0] for item in records]
    control_modes = [item[1] for item in records]
    error_codes = [item[2] for item in records]
    error_messages = [item[3] for item in records]
    collisions_1 = [item[4] for item in records]
    collisions_2 = [item[5] for item in records]
    frame_names_samples = [item[6] for item in records]
    twist_samples = [item[7] for item in records]
    twist_type_evidence_samples = [item[8] for item in records]

    gates.add(
        f"{prefix} documented motion-mode values",
        all(value in MOTION_MODE_MAP for value in modes),
        f"modes={modes!r}, labels={[MOTION_MODE_MAP.get(value, 'UNDOCUMENTED') for value in modes]!r}",
    )
    exposed_control_modes = [value for value in control_modes if value is not None]
    control_mode_exposure_consistent = len(exposed_control_modes) == len(control_modes)
    gates.add(
        f"{prefix} control_mode binding exposure consistent",
        control_mode_exposure_consistent,
        f"control_modes="
        f"{[CONTROL_MODE_NOT_EXPOSED if value is None else value for value in control_modes]!r}",
    )
    gates.add(
        f"{prefix} exposed control_mode contract",
        bool(exposed_control_modes)
        and all(value in CONTROL_MODE_MAP for value in exposed_control_modes),
        (
            f"{CONTROL_MODE_NOT_EXPOSED}; required readable documented control_mode"
            if not exposed_control_modes
            else f"values={exposed_control_modes!r}, "
            f"labels={[CONTROL_MODE_MAP.get(value, 'UNDOCUMENTED') for value in exposed_control_modes]!r}"
        ),
    )
    gates.add(
        f"{prefix} motion status stable across samples",
        len(set(modes)) == 1
        and control_mode_exposure_consistent
        and len(set(exposed_control_modes)) <= 1,
        f"modes={modes!r}, control_modes="
        f"{[CONTROL_MODE_NOT_EXPOSED if value is None else value for value in control_modes]!r}",
    )
    gates.add(
        f"{prefix} normal idle-SERVO status",
        all(value == 1 for value in modes),
        f"modes={modes!r}; GDK 4.1.5: 0=STOP, 1=SERVO, 2=PLANNING; "
        "91 requires stable mode=1 while physical-stillness and source-concurrency gates pass",
    )
    gates.add(
        f"{prefix} control_mode informational value",
        bool(exposed_control_modes),
        (
            f"values={exposed_control_modes!r}, "
            f"labels={[CONTROL_MODE_MAP.get(value, 'UNDOCUMENTED') for value in exposed_control_modes]!r}; "
            "no value is forced and set_control_mode() is forbidden"
            if exposed_control_modes
            else f"{CONTROL_MODE_NOT_EXPOSED}; blocked"
        ),
    )
    frame_names_stable = all(
        names == frame_names_samples[0] for names in frame_names_samples[1:]
    )
    gates.add(
        f"{prefix} motion-status frame set stable",
        frame_names_stable,
        f"frame_names={frame_names_samples!r}",
    )
    gates.add(
        f"{prefix} nested twist/vector runtime types recorded",
        all(bool(sample) for sample in twist_type_evidence_samples),
        f"samples={twist_type_evidence_samples!r}",
    )
    max_linear = max(
        (
            abs(value)
            for sample in twist_samples
            for linear, _ in sample
            for value in linear
        ),
        default=math.inf,
    )
    max_angular = max(
        (
            abs(value)
            for sample in twist_samples
            for _, angular in sample
            for value in angular
        ),
        default=math.inf,
    )
    gates.add(
        f"{prefix} robot frames physically still",
        max_linear <= MAX_FRAME_LINEAR_VELOCITY_M_S
        and max_angular <= MAX_FRAME_ANGULAR_VELOCITY_RAD_S,
        f"max_linear={max_linear:.6f} m/s (limit={MAX_FRAME_LINEAR_VELOCITY_M_S:.6f}); "
        f"max_angular={max_angular:.6f} rad/s "
        f"(limit={MAX_FRAME_ANGULAR_VELOCITY_RAD_S:.6f})",
    )
    gates.add(
        f"{prefix} motion status error-free",
        all(value == 0 for value in error_codes),
        f"error_codes={error_codes!r}, error_messages={error_messages!r}",
    )
    gates.add(
        f"{prefix} no reported collision pairs",
        all(not value for value in collisions_1) and all(not value for value in collisions_2),
        f"collision_pairs_1={collisions_1!r}, collision_pairs_2={collisions_2!r}",
    )
    return statuses[-1]



def build_target_positions(captured: Sequence[float], action: Action) -> List[float]:
    if len(captured) != EXPECTED_COUNT:
        return [float(value) for value in captured]
    return [float(captured[i]) + float(action.offsets_rad[i]) for i in range(EXPECTED_COUNT)]


def validate_target(captured: Sequence[float], target: Sequence[float], action: Action,
                    gates: GateResult, prefix: str) -> None:
    gates.add(f"{prefix} captured vector count", len(captured) == EXPECTED_COUNT, f"actual={len(captured)}")
    gates.add(f"{prefix} target vector count", len(target) == EXPECTED_COUNT, f"actual={len(target)}")
    if len(captured) != EXPECTED_COUNT or len(target) != EXPECTED_COUNT:
        return
    finite = all(math.isfinite(float(value)) for value in target)
    gates.add(f"{prefix} target values finite", finite, "all finite" if finite else repr(target))
    differences = [float(t) - float(c) for c, t in zip(captured, target)]
    expected = list(action.offsets_rad)
    offsets_ok = all(math.isclose(differences[i], expected[i], rel_tol=0.0, abs_tol=1e-12)
                     for i in range(EXPECTED_COUNT))
    gates.add(f"{prefix} immutable-baseline pose offsets", offsets_ok,
              f"required={expected!r}; actual={differences!r}")
    changed = tuple(i for i, delta in enumerate(differences) if abs(delta) > 1e-12)
    required_changed = tuple() if action.is_restore else action.controlled_indices
    gates.add(f"{prefix} exact pose joint set", changed == required_changed,
              f"actual={changed!r}, required={required_changed!r}")
    limits_ok = True; failures: List[str] = []
    for index, (name, minimum, maximum) in enumerate(RIGHT_O10_CONTRACT):
        value = float(target[index])
        if not minimum <= value <= maximum:
            limits_ok = False; failures.append(f"{name}={value} outside [{minimum}, {maximum}]")
    gates.add(f"{prefix} all targets within SDK limits", limits_ok,
              "all within limits" if limits_ok else "; ".join(failures))
    margin_indices = action.controlled_indices if action.controlled_indices else tuple(range(EXPECTED_COUNT))
    margins = []
    for index in margin_indices:
        name, minimum, maximum = RIGHT_O10_CONTRACT[index]
        value = float(target[index]); margin = min(value - minimum, maximum - value)
        margins.append((index, name, value, margin))
    margin_ok = all(item[3] >= REQUIRED_TARGET_LIMIT_MARGIN_RAD for item in margins)
    gates.add(f"{prefix} pose targets retain limit margin", margin_ok,
              f"required>={REQUIRED_TARGET_LIMIT_MARGIN_RAD:.12f}; margins={margins!r}")


def validate_live_start(captured: Snapshot, live: Snapshot, target: Sequence[float],
                        action: Action, gates: GateResult, prefix: str) -> None:
    if len(captured.positions) != EXPECTED_COUNT or len(live.positions) != EXPECTED_COUNT:
        gates.add(f"{prefix} live/captured vector count", False, "invalid vector length")
        return
    baseline_drifts = [abs(live.positions[i] - captured.positions[i]) for i in range(EXPECTED_COUNT)]
    max_baseline_drift = max(baseline_drifts)
    if action.is_restore:
        gates.add(f"{prefix} restore baseline anchoring", True,
                  f"max_live_to_captured={max_baseline_drift:.12f} rad")
    else:
        allowed_offsets = ACTION_ALLOWED_START_OFFSETS_RAD[action.key]
        candidates: List[Tuple[float, Tuple[float, ...], List[float]]] = []
        for required_offsets in allowed_offsets:
            required_start = [captured.positions[i] + required_offsets[i]
                              for i in range(EXPECTED_COUNT)]
            drifts = [abs(live.positions[i] - required_start[i])
                      for i in range(EXPECTED_COUNT)]
            candidates.append((max(drifts), required_offsets, drifts))
        max_start_drift, matched_offsets, start_drifts = min(candidates, key=lambda row: row[0])
        start_tolerance = ACTION_START_TOLERANCE_RAD[action.key]
        gates.add(
            f"{prefix} live near an allowed start pose",
            max_start_drift <= start_tolerance,
            f"action={action.action_id}; max={max_start_drift:.12f} rad; "
            f"required<={start_tolerance:.12f}; matched_offsets={list(matched_offsets)!r}; "
            f"allowed_count={len(allowed_offsets)}; drifts={start_drifts!r}",
        )
    command_components = [abs(float(target[i]) - live.positions[i]) for i in range(EXPECTED_COUNT)]
    maximum = max(command_components)
    limit = MAX_RESTORE_COMMAND_COMPONENT_RAD if action.is_restore else MAX_POSE_COMMAND_COMPONENT_RAD
    gates.add(f"{prefix} maximum command step", maximum <= limit + 1e-12,
              f"max_component={maximum:.12f} rad; limit={limit:.12f} rad; components={command_components!r}")

def build_payload(gdk_module: Any, target: Sequence[float]) -> Any:
    payload = gdk_module.JointStates(); payload.group = EXPECTED_GROUP; states = []
    for value in target:
        state = gdk_module.JointState(); state.position = float(value); states.append(state)
    payload.states = states; payload.nums = len(states); return payload

def payload_positions(payload: Any) -> List[float]:
    return [float(read_field(state, "position")) for state in list(read_field(payload, "states"))]

def validate_payload(payload: Any, target: Sequence[float], gates: GateResult, prefix: str) -> None:
    try:
        group = read_field(payload, "group"); nums = read_field(payload, "nums")
        states = list(read_field(payload, "states")); positions = payload_positions(payload)
    except Exception as exc:
        gates.add(f"{prefix} payload structure", False, short_exception(exc)); return
    gates.add(f"{prefix} payload group", group == EXPECTED_GROUP, f"actual={group!r}")
    gates.add(f"{prefix} payload nums", nums == EXPECTED_COUNT, f"actual={nums!r}")
    gates.add(f"{prefix} payload state count", len(states) == EXPECTED_COUNT, f"actual={len(states)}")
    gates.add(f"{prefix} nums equals states", nums == len(states), f"nums={nums!r}, len={len(states)}")
    expected = [float(v) for v in target]
    gates.add(f"{prefix} payload exactly equals target", positions == expected,
              "exact 10-value equality" if positions == expected else repr(positions))

def _maximum_indexed(values: Sequence[Tuple[int, float]]) -> Tuple[Optional[int], float]:
    if not values:
        return None, 0.0
    index, value = max(values, key=lambda item: item[1])
    return int(index), float(value)

def snapshots_fresh(baseline: Snapshot, fresh: Snapshot, action: Action,
                    gates: GateResult) -> FreshDriftAssessment:
    """Apply role-aware pre-confirmation versus Fresh drift policy."""
    names_same = baseline.names == fresh.names == list(EXPECTED_NAMES)
    gates.add("fresh recheck exact joint order", names_same, "exact" if names_same else "changed")
    if len(baseline.positions) != EXPECTED_COUNT or len(fresh.positions) != EXPECTED_COUNT:
        gates.add("fresh target joint strict drift", False, "invalid vector length")
        gates.add("fresh non-target hard-stop drift", False, "invalid vector length")
        return FreshDriftAssessment(float("inf"), None, float("inf"), None)
    drifts = [abs(float(a) - float(b)) for a, b in zip(baseline.positions, fresh.positions)]
    target_index, target_max = _maximum_indexed([(i, drifts[i]) for i in action.controlled_indices])
    non_target_index, non_target_max = _maximum_indexed(
        [(i, drifts[i]) for i in range(EXPECTED_COUNT) if i not in action.controlled_indices]
    )
    target_detail = (
        f"max_drift={target_max:.12f} rad at [{target_index}] "
        f"{EXPECTED_NAMES[target_index] if target_index is not None else 'none'}; "
        f"strict_tolerance={TARGET_FRESHNESS_TOLERANCE_RAD:.12f} rad; "
        f"controlled={[(i, drifts[i]) for i in action.controlled_indices]!r}"
    )
    gates.add("fresh target joint strict drift",
              target_max <= TARGET_FRESHNESS_TOLERANCE_RAD, target_detail)
    non_target_detail = (
        f"max_drift={non_target_max:.12f} rad at [{non_target_index}] "
        f"{EXPECTED_NAMES[non_target_index] if non_target_index is not None else 'none'}; "
        f"monitor={NON_TARGET_MONITOR_THRESHOLD_RAD:.12f} rad; "
        f"hard_stop={NON_TARGET_HARD_STOP_RAD:.12f} rad"
    )
    gates.add("fresh non-target drift monitored", True, non_target_detail)
    gates.add("fresh non-target hard-stop drift",
              non_target_max <= NON_TARGET_HARD_STOP_RAD, non_target_detail)
    if NON_TARGET_MONITOR_THRESHOLD_RAD < non_target_max <= NON_TARGET_HARD_STOP_RAD:
        gates.warnings.append(
            "non-target Fresh drift exceeds the monitoring threshold but remains within the "
            f"evidence-derived hard stop: {non_target_detail}"
        )
    return FreshDriftAssessment(target_max, target_index, non_target_max, non_target_index)

def gate_disposition(gates: GateResult) -> str:
    """Classify failures fail-safe: only known transient checks are soft."""
    failed = [item.name for item in gates.checks if not item.passed]
    if not failed:
        return "PASS"
    soft_names = {
        "fresh target joint strict drift",
    }
    soft_contains = (
        "live near required start pose",
        "maximum command step",
    )
    soft_suffixes = (
        "hand is still",
        "robot frames physically still",
    )
    all_soft = all(name in soft_names or name.endswith(soft_suffixes) or any(token in name for token in soft_contains)
                   for name in failed)
    return "SOFT_BLOCK" if all_soft else "HARD_BLOCK"

def emit_checks(gates: GateResult, reporter: Reporter, title: str) -> None:
    reporter.section(title)
    for item in gates.checks:
        reporter.emit(f"{'PASS' if item.passed else 'FAIL':4} | {item.name} | {item.detail}")
    for warning in gates.warnings: reporter.emit(f"WARN | {warning}")
    reporter.emit(f"gate verdict : {'PASS' if gates.passed else 'FAIL'}")

def emit_snapshot(snapshot: Snapshot, target: Sequence[float], action: Action,
                  reporter: Reporter, title: str) -> None:
    reporter.section(title); reporter.emit(f"action     : {action.action_id} | {action.label}")
    reporter.emit(f"controlled : {snapshot.controlled}"); reporter.emit(f"type       : {snapshot.end_type!r}")
    reporter.emit(f"anchor mode: {'RESTORE captured baseline' if action.is_restore else 'fixed captured-baseline offsets'}")
    reporter.emit(f"pose offsets: {list(action.offsets_rad)!r}")
    reporter.emit("idx | joint name                              | live(rad)      | target(rad)    | command(rad)")
    reporter.emit("-" * 112)
    for index, name in enumerate(snapshot.names):
        current = snapshot.positions[index]; value = float(target[index])
        reporter.emit(f"{index:>3} | {name:<39} | {current:>14.9f} | {value:>14.9f} | {value-current:>+11.6f}")

def transmit_once(robot: Any, payload: Any) -> Any:
    """The one and only motion/control API call site in this source file."""
    return robot.move_ee_pos(payload)

def settled_now(valid_samples: Sequence[ResponseSample], target: Sequence[float],
                indices: Sequence[int]) -> bool:
    if len(valid_samples) < SETTLE_CONSECUTIVE_SAMPLES: return False
    tail = valid_samples[-SETTLE_CONSECUTIVE_SAMPLES:]
    return all(abs(sample.positions[index] - float(target[index])) <= SETTLE_BAND_RAD
               for sample in tail for index in indices)

def collect_response_samples(robot: Any, initial_positions: Sequence[float], target: Sequence[float],
                             action: Action, min_seconds: float, max_seconds: float,
                             sample_interval: float, reporter: Reporter,
                             time_origin: Optional[float] = None) -> List[ResponseSample]:
    collection_start = time.monotonic(); origin = collection_start if time_origin is None else float(time_origin)
    deadline = collection_start + max_seconds; samples: List[ResponseSample] = []
    previous_valid = [float(v) for v in initial_positions]; number = 0
    while time.monotonic() <= deadline:
        number += 1; started = time.monotonic(); elapsed = started - origin
        try:
            value, _ = get_end_state_with_retry(robot, retries=1, interval=0.0)
            local = GateResult(); snapshot = extract_snapshot(value, local, f"response[{number}]")
            if snapshot is None: raise RuntimeError("response snapshot unavailable")
            errors = [snapshot.positions[i] - float(target[i]) for i in range(EXPECTED_COUNT)]
            essential = [item.name for item in local.checks if not item.passed and not item.name.endswith("hand is still")]
            jump = max(abs(snapshot.positions[i] - previous_valid[i]) for i in range(EXPECTED_COUNT))
            if jump > MAX_SAMPLE_JUMP_RAD: essential.append(f"sample jump {jump:.6f} > {MAX_SAMPLE_JUMP_RAD:.6f} rad")
            valid = not essential; note = "" if valid else "failed: " + ", ".join(essential)
            sample = ResponseSample(elapsed, list(snapshot.positions), list(snapshot.velocities), errors, valid, note)
            samples.append(sample)
            if valid: previous_valid = list(snapshot.positions)
            controlled_error = max(abs(errors[i]) for i in action.controlled_indices)
            non_target_drift = max((abs(snapshot.positions[i] - float(initial_positions[i]))
                                    for i in range(EXPECTED_COUNT) if i not in action.controlled_indices), default=0.0)
            controlled_text = ", ".join(f"{i}:{snapshot.positions[i]:.9f}/{errors[i]:+.9f}" for i in action.controlled_indices)
            reporter.emit(f"sample {number:03d}: t={elapsed:.4f}s, controlled(pos/error)=[{controlled_text}], "
                          f"max_controlled_error={controlled_error:.6f}, max_other_drift={non_target_drift:.6f}, "
                          f"valid={'YES' if valid else 'NO'}{'; '+note if note else ''}")
        except Exception as exc:
            note = short_exception(exc); samples.append(ResponseSample(elapsed, [], [], [], False, note))
            reporter.emit(f"sample {number:03d}: t={elapsed:.4f}s, read error ({note})")
        valid_samples = [s for s in samples if s.valid and len(s.positions) == EXPECTED_COUNT]
        collection_elapsed = time.monotonic() - collection_start
        if collection_elapsed >= min_seconds and settled_now(valid_samples, target, action.controlled_indices):
            reporter.emit("adaptive sampling stop: minimum window complete and all controlled joints settled")
            break
        remaining = sample_interval - (time.monotonic() - started)
        if remaining > 0: time.sleep(remaining)
    return samples

def calculate_action_metrics(action: Action, samples: Sequence[ResponseSample],
                             initial: Sequence[float], target: Sequence[float]) -> ActionMetrics:
    valid = [s for s in samples if s.valid and len(s.positions) == EXPECTED_COUNT and len(s.velocities) == EXPECTED_COUNT]
    invalid_count = len(samples) - len(valid); invalid_ratio = invalid_count / len(samples) if samples else 1.0
    if len(valid) < MIN_RESPONSE_SAMPLES:
        raise RuntimeError(f"insufficient valid samples: {len(valid)}; required>={MIN_RESPONSE_SAMPLES}")
    joints: List[JointMetric] = []
    metric_indices = tuple(index for index in action.controlled_indices
                           if abs(float(target[index]) - float(initial[index])) > 1e-9)
    if not metric_indices:
        raise RuntimeError("no non-zero controlled command components available for metrics")
    for index in metric_indices:
        initial_value = float(initial[index]); target_value = float(target[index]); command = target_value - initial_value
        progresses = [(s.positions[index] - initial_value) / command for s in valid]
        onset = low = high = None
        for sample, progress in zip(valid, progresses):
            if onset is None and progress >= ONSET_FRACTION: onset = sample.elapsed_seconds
            if low is None and progress >= RISE_LOW_FRACTION: low = sample.elapsed_seconds
            if high is None and progress >= RISE_HIGH_FRACTION: high = sample.elapsed_seconds
        rise = high - low if low is not None and high is not None and high >= low else None
        settle = None; errors = [abs(s.positions[index] - target_value) for s in valid]
        for pos in range(len(valid)):
            if pos + SETTLE_CONSECUTIVE_SAMPLES <= len(valid) and all(e <= SETTLE_BAND_RAD for e in errors[pos:]):
                settle = valid[pos].elapsed_seconds; break
        steady = valid[-STEADY_STATE_WINDOW_SAMPLES:]
        steady_position = sum(s.positions[index] for s in steady) / len(steady)
        final = valid[-1].positions[index]; observed = final - initial_value; completion = observed / command
        peak = max(progresses)
        joints.append(JointMetric(index, EXPECTED_NAMES[index], initial_value, target_value, command,
                                  final, observed, completion, abs(final-target_value),
                                  abs(steady_position-target_value), peak,
                                  max(0.0, peak-1.0)*abs(command), onset, rise, settle,
                                  max(abs(s.velocities[index]) for s in valid)))
    max_other = max((abs(s.positions[i] - float(initial[i])) for s in valid
                     for i in range(EXPECTED_COUNT) if i not in action.controlled_indices), default=0.0)
    response = all(j.completion_fraction >= MIN_COMPLETION_FRACTION and
                   j.final_abs_error <= TARGET_TOLERANCE_RAD for j in joints)
    settled = all(j.settling_time_seconds is not None for j in joints)
    quality = invalid_ratio <= MAX_INVALID_SAMPLE_RATIO
    no_response = all(j.peak_progress_fraction < ONSET_FRACTION for j in joints)
    if not quality:
        result = "DATA_FAIL"
    elif response:
        result = "PASS"
    elif no_response:
        result = "NO_RESPONSE"
    else:
        result = "PARTIAL_RESPONSE"
    detail_parts = []
    if result == "NO_RESPONSE":
        detail_parts.append("controlled response did not reach 10% onset")
    elif result == "PARTIAL_RESPONSE":
        detail_parts.append("response observed but completion/target tolerance not accepted")
    if not quality: detail_parts.append(f"invalid ratio {invalid_ratio:.3f} exceeds {MAX_INVALID_SAMPLE_RATIO:.3f}")
    return ActionMetrics(action.action_id, action.label, action.controlled_indices, len(samples), len(valid),
                         invalid_count, invalid_ratio, valid[-1].elapsed_seconds, max_other, response,
                         settled, result, "; ".join(detail_parts) or "response and sample quality accepted", joints)

def optional_seconds(value: Optional[float]) -> str:
    return "not observed" if value is None else f"{value:.6f} s"

def emit_action_metrics(metrics: ActionMetrics, reporter: Reporter) -> None:
    reporter.section(f"[ACTION METRICS {metrics.action_id}]")
    reporter.emit(f"result                    : {metrics.result}")
    reporter.emit(f"detail                    : {metrics.detail}")
    reporter.emit(f"valid/total/invalid       : {metrics.valid_samples}/{metrics.total_samples}/{metrics.invalid_samples}")
    reporter.emit(f"invalid ratio             : {metrics.invalid_ratio:.6f}")
    reporter.emit(f"duration                  : {metrics.duration_seconds:.6f} s")
    reporter.emit(f"max non-target drift      : {metrics.max_non_target_drift_rad:.12f} rad")
    reporter.emit(f"response observed         : {'YES' if metrics.response_observed else 'NO'}")
    reporter.emit(f"all controlled settled    : {'YES' if metrics.settled else 'NO'}")
    for j in metrics.joints:
        reporter.emit(f"joint [{j.joint_index}] {j.joint_name}")
        reporter.emit(f"  command/observed        : {j.command_delta:+.12f} / {j.observed_delta:+.12f} rad")
        reporter.emit(f"  completion              : {100.0*j.completion_fraction:.3f}%")
        reporter.emit(f"  target/final/error      : {j.target_position:.12f} / {j.final_position:.12f} / {j.final_abs_error:.12f} rad")
        reporter.emit(f"  steady-state error      : {j.steady_state_error:.12f} rad")
        reporter.emit(f"  onset / rise / settle   : {optional_seconds(j.onset_latency_seconds)} / "
                      f"{optional_seconds(j.rise_time_10_90_seconds)} / {optional_seconds(j.settling_time_seconds)}")
        reporter.emit(f"  peak progress/overshoot : {j.peak_progress_fraction:.6f} / {j.overshoot_rad:.12f} rad")
        reporter.emit(f"  command/observed deg    : {math.degrees(j.command_delta):+.6f} / {math.degrees(j.observed_delta):+.6f} deg")
        reporter.emit(f"  max abs velocity        : {j.max_abs_velocity:.9f} rad/s")


def request_visibility_observation(action: Action, reporter: Reporter) -> str:
    """Record operator evidence only; this function never reaches a control API."""
    reporter.section(f"[OPERATOR OBSERVATION {action.action_id}]")
    reporter.emit("Look only after readback sampling has finished.  H always means stop closing.")
    if action.key in ("2", "3", "4"):
        reporter.emit("V=safe/visible expected opening, W=wrong direction, H=unsafe, U=unsure, Enter=not recorded.")
        prompt="opening [V/W/H/U/Enter]> "
        mapping={"V":"VISIBLE_SAFE_OPENING","W":"WRONG_DIRECTION","H":"HARD_OR_UNSAFE","U":"UNSURE","":"NOT_RECORDED"}
    elif action.key == "5":
        reporter.emit("C=expected closing with clearance, W=wrong direction, H=unsafe/contact too early, U=unsure.")
        prompt="pregrasp [C/W/H/U/Enter]> "
        mapping={"C":"EXPECTED_CLOSING_WITH_CLEARANCE","W":"WRONG_DIRECTION","H":"HARD_OR_UNSAFE","U":"UNSURE","":"NOT_RECORDED"}
    elif action.key in ("6", "7"):
        reporter.emit("G=gentle/even contact, N=no contact, H=hard/unsafe contact, U=unsure, Enter=not recorded.")
        prompt="contact [G/N/H/U/Enter]> "
        mapping={"G":"GENTLE_EVEN_CONTACT","N":"NO_CONTACT_OBSERVED","H":"HARD_OR_UNSAFE_CONTACT","U":"UNSURE","":"NOT_RECORDED"}
    elif action.key == "8":
        reporter.emit("S=stable/even candidate while still supported, N=not retained, H=hard/unsafe, U=unsure.")
        prompt="grasp candidate [S/N/H/U/Enter]> "
        mapping={"S":"STABLE_EVEN_SUPPORTED_CANDIDATE","N":"NOT_RETAINED","H":"HARD_OR_UNSAFE_CONTACT","U":"UNSURE","":"NOT_RECORDED"}
    elif action.key in ("9", "A"):
        reporter.emit("O=opened/released as expected, W=wrong direction, H=unsafe, U=unsure.")
        prompt="release [O/W/H/U/Enter]> "
        expected="RELEASE_L1_CONFIRMED" if action.key=="9" else "RELEASE_WIDE_CONFIRMED"
        mapping={"O":expected,"W":"WRONG_DIRECTION","H":"HARD_OR_UNSAFE","U":"UNSURE","":"NOT_RECORDED"}
    elif action.key == "B":
        reporter.emit("C=returned toward verified OPEN L1 as expected, W=wrong direction, H=unsafe, U=unsure.")
        prompt="return [C/W/H/U/Enter]> "
        mapping={"C":"RETURN_OPEN_L1_CONFIRMED","W":"WRONG_DIRECTION","H":"HARD_OR_UNSAFE","U":"UNSURE","":"NOT_RECORDED"}
    else:
        prompt="observation [Enter]> "; mapping={"":"NOT_RECORDED"}
    try:
        response=input(prompt)
    except (EOFError,KeyboardInterrupt):
        reporter.emit("Operator observation not recorded."); return "NOT_RECORDED"
    observation=mapping.get(response.strip().upper(),"INVALID_NOT_RECORDED")
    reporter.emit(f"operator observation : {observation}")
    return observation

def final_restore_baseline_error(record: ActionRecord, captured: Snapshot) -> Optional[float]:
    valid = [sample for sample in record.samples
             if sample.valid and len(sample.positions) == EXPECTED_COUNT]
    if not valid or len(captured.positions) != EXPECTED_COUNT:
        return None
    final = valid[-1].positions
    return max(abs(float(final[i]) - float(captured.positions[i]))
               for i in range(EXPECTED_COUNT))


def confirmation_matches(response: str, action: Action) -> bool:
    return response == action.token


def request_confirmation(action: Action, reporter: Reporter) -> bool:
    reporter.section(f"[CONFIRM ACTION {action.action_id}]")
    reporter.emit(f"REAL ACTION: {action.label}; controlled indices={action.controlled_indices}")
    reporter.emit(f"Captured-baseline offsets: {list(action.offsets_rad)!r}")
    reporter.emit("Exactly one move_ee_pos payload will be sent. There is no automatic return.")
    if action.key in ("5", "6", "7", "8"):
        reporter.emit("SUPPORTED-PRODUCT CLOSING STAGE: no lift; hands clear; stop escalation on hard/unsafe contact.")
    elif action.key in ("9", "A"):
        reporter.emit("RELEASE STAGE: keep product supported and hands clear until motion and sampling finish.")
    elif action.key == "B":
        reporter.emit("FREE-SPACE RETURN: product must already be removed and hands clear.")
    elif action.is_restore:
        reporter.emit("RESTORE requires the product-removal checkpoint whenever product contact was entered.")
    else:
        reporter.emit("FREE-SPACE TRANSITION: keep hands and unexpected objects out of the hand.")
    reporter.emit(f"Type exactly {action.token} (uppercase, no spaces). Any difference cancels:")
    try:
        response = input("confirmation> ")
    except (EOFError, KeyboardInterrupt):
        reporter.emit("Confirmation cancelled. No command sent.")
        return False
    accepted = confirmation_matches(response, action)
    reporter.emit("Exact pose token accepted." if accepted else "Confirmation mismatch. No command sent.")
    return accepted


def countdown(seconds: int, reporter: Reporter) -> None:
    reporter.section("[FINAL COUNTDOWN - CTRL+C TO ABORT]")
    for remaining in range(seconds, 0, -1):
        reporter.emit(f"transmission in {remaining} ..."); time.sleep(1.0)

def make_paths(report_dir: Optional[str]) -> Tuple[Path, Path, Path, Path]:
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    directory = Path(report_dir).expanduser().resolve() if report_dir else Path(__file__).resolve().parent
    return (directory / f"{FILE_STEM}_report_{stamp}.txt",
            directory / f"{FILE_STEM}_trace_{stamp}.csv",
            directory / f"{FILE_STEM}_summary_{stamp}.csv",
            directory / f"{FILE_STEM}_poses_{stamp}.csv")


def write_trace_csv(path: Path, records: Sequence[ActionRecord]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    header = ["action_sequence", "action_id", "action_label", "sample", "elapsed_seconds", "valid", "note"]
    for prefix in ("position_rad", "velocity_rad_s", "target_error_rad", "initial_drift_rad"):
        header.extend(f"{prefix}_{i}_{name}" for i, name in enumerate(EXPECTED_NAMES))
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.writer(handle); writer.writerow(header)
        for record in records:
            for number, sample in enumerate(record.samples, 1):
                row: List[Any] = [record.sequence, record.action.action_id, record.action.label, number,
                                  f"{sample.elapsed_seconds:.9f}", "1" if sample.valid else "0", sample.note]
                if len(sample.positions) == EXPECTED_COUNT and len(record.initial_positions) == EXPECTED_COUNT:
                    row.extend(f"{v:.12f}" for v in sample.positions)
                    row.extend(f"{v:.12f}" for v in sample.velocities)
                    row.extend(f"{v:.12f}" for v in sample.target_errors)
                    row.extend(f"{sample.positions[i]-record.initial_positions[i]:.12f}" for i in range(EXPECTED_COUNT))
                else: row.extend([""] * (EXPECTED_COUNT*4))
                writer.writerow(row)


def write_summary_csv(path: Path, records: Sequence[ActionRecord]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    header = ["action_sequence", "action_id", "action_label", "joint_index", "joint_name",
              "command_rad", "observed_delta_rad", "completion_percent", "final_error_rad",
              "max_other_joint_drift_rad", "invalid_samples", "total_samples",
              "fresh_target_max_drift_rad", "fresh_target_max_joint_index",
              "fresh_non_target_max_drift_rad", "fresh_non_target_max_joint_index",
              "fresh_non_target_max_joint_name", "gate_disposition", "operator_visibility",
               "restore_max_baseline_error_rad", "result", "detail"]
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.writer(handle); writer.writerow(header)
        for record in records:
            fresh_target = "" if record.fresh_target_max_drift_rad is None else f"{record.fresh_target_max_drift_rad:.12f}"
            fresh_target_index = "" if record.fresh_target_max_joint_index is None else record.fresh_target_max_joint_index
            fresh_other = "" if record.fresh_non_target_max_drift_rad is None else f"{record.fresh_non_target_max_drift_rad:.12f}"
            fresh_other_index = "" if record.fresh_non_target_max_joint_index is None else record.fresh_non_target_max_joint_index
            fresh_other_name = ("" if record.fresh_non_target_max_joint_index is None
                                else EXPECTED_NAMES[record.fresh_non_target_max_joint_index])
            gate_fields = [fresh_target, fresh_target_index, fresh_other, fresh_other_index,
                           fresh_other_name, record.gate_disposition, record.operator_visibility,
                           "" if record.restore_max_baseline_error_rad is None else f"{record.restore_max_baseline_error_rad:.12f}"]
            if record.metrics:
                for joint in record.metrics.joints:
                    writer.writerow([record.sequence, record.action.action_id, record.action.label,
                                     joint.joint_index, joint.joint_name, f"{joint.command_delta:.12f}",
                                     f"{joint.observed_delta:.12f}", f"{100*joint.completion_fraction:.6f}",
                                     f"{joint.final_abs_error:.12f}", f"{record.metrics.max_non_target_drift_rad:.12f}",
                                     record.metrics.invalid_samples, record.metrics.total_samples] + gate_fields +
                                    [record.result, record.detail])
            else:
                writer.writerow([record.sequence, record.action.action_id, record.action.label,
                                 "", "", "", "", "", "", "", "", ""] + gate_fields +
                                [record.result, record.detail])


def write_pose_csv(path: Path, records: Sequence[ActionRecord]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    latest = {record.action.key: record for record in records}
    header = ["selection", "action_id", "label", "is_restore", "controlled_indices",
              "offsets_rad", "transmitted", "operator_visibility", "result", "detail"]
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.writer(handle); writer.writerow(header)
        for action in ACTIONS:
            record = latest.get(action.key)
            writer.writerow([action.key, action.action_id, action.label, int(action.is_restore),
                             repr(action.controlled_indices), repr(action.offsets_rad),
                             int(bool(record and record.transmitted)),
                             record.operator_visibility if record else "",
                             record.result if record else "", record.detail if record else ""])


def emit_pose_summary(reporter: Reporter, records: Sequence[ActionRecord]) -> None:
    latest = {record.action.key: record for record in records}
    reporter.section("[91 v5 PRODUCT GRASP-POSE RANGE CHARACTERIZATION SUMMARY]")
    reporter.emit("key | action                         | state/result")
    reporter.emit("-" * 112)
    for action in ACTIONS:
        record = latest.get(action.key)
        state = "AVAILABLE" if record is None else f"{record.result}; transmitted={record.transmitted}; observation={record.operator_visibility}"
        reporter.emit(f"{action.key:>3} | {action.action_id:<30} | {state}")


def _qualified_record(records: Sequence[ActionRecord], key: str,
                      observations: Sequence[str], require_pass: bool=True) -> bool:
    for record in reversed(records):
        if record.action.key == key:
            result_ok = record.result == "PASS" if require_pass else record.result not in HARD_RESULT_STATES
            return bool(record.transmitted and record.api_accepted and result_ok and
                        record.operator_visibility in set(observations))
    return False


def opening_is_qualified(records: Sequence[ActionRecord], key: str) -> bool:
    return _qualified_record(records,key,("VISIBLE_SAFE_OPENING",))


def pregrasp_is_qualified(records: Sequence[ActionRecord]) -> bool:
    return _qualified_record(records,"5",("EXPECTED_CLOSING_WITH_CLEARANCE",))


def contact_is_qualified(records: Sequence[ActionRecord], key: str) -> bool:
    return _qualified_record(records,key,("GENTLE_EVEN_CONTACT","NO_CONTACT_OBSERVED"))


def release_l1_is_qualified(records: Sequence[ActionRecord]) -> bool:
    return _qualified_record(records,"9",("RELEASE_L1_CONFIRMED",),require_pass=False)


def release_wide_is_qualified(records: Sequence[ActionRecord]) -> bool:
    return _qualified_record(records,"A",("RELEASE_WIDE_CONFIRMED",),require_pass=False)


def return_open_is_qualified(records: Sequence[ActionRecord]) -> bool:
    return _qualified_record(records,"B",("RETURN_OPEN_L1_CONFIRMED",),require_pass=False)

def request_manual_checkpoint(token: str, title: str, lines: Sequence[str], reporter: Reporter) -> bool:
    reporter.section(title)
    for line in lines:
        reporter.emit(line)
    reporter.emit(f"Type exactly {token} (uppercase, underscores, no spaces). Any difference cancels:")
    try:
        response = input("checkpoint> ")
    except (EOFError, KeyboardInterrupt):
        reporter.emit("Checkpoint cancelled.")
        return False
    accepted = response == token
    reporter.emit("Checkpoint accepted." if accepted else "Checkpoint mismatch; state unchanged.")
    return accepted


def emit_menu(reporter: Reporter, executed: Set[str], latched: bool,
              pose_active: Optional[str], records: Sequence[ActionRecord],
              product_ready: bool, product_removed: bool) -> None:
    reporter.section("[91 v5 RIGHT-O10 PRODUCT GRASP-POSE RANGE MENU]")
    reporter.emit("[1] Current HOLD / compare live state with immutable captured baseline (no command)")
    for action in ACTIONS:
        if action.is_restore:
            if product_ready:
                state="BLOCKED: complete 9/A release and X removal first"
            elif pose_active=="A":
                state="BLOCKED: complete X removal and B return first"
            elif pose_active=="B":
                state="AVAILABLE" if return_open_is_qualified(records) else "LOCKED: qualified B return required"
            else:
                state="REQUIRED" if pose_active else "NOT NEEDED"
        elif action.key in executed:
            state="DONE"
        elif action.key=="2":
            state="AVAILABLE" if pose_active is None else "LOCKED: restore/finish active path first"
        elif action.key=="3":
            state="AVAILABLE" if pose_active=="2" and opening_is_qualified(records,"2") else "LOCKED: qualified L1 required"
        elif action.key=="4":
            state="AVAILABLE" if pose_active=="3" and opening_is_qualified(records,"3") else "LOCKED: qualified L2 required"
        elif action.key=="5":
            state="AVAILABLE" if pose_active=="4" and opening_is_qualified(records,"4") and product_ready else "LOCKED: qualified L3 + P checkpoint required"
        elif action.key=="6":
            state="AVAILABLE" if pose_active=="5" and pregrasp_is_qualified(records) and product_ready else "LOCKED: qualified PREGRASP required"
        elif action.key=="7":
            state="AVAILABLE" if pose_active=="6" and contact_is_qualified(records,"6") and product_ready else "LOCKED: qualified CONTACT_L1 required"
        elif action.key=="8":
            state="AVAILABLE" if pose_active=="7" and contact_is_qualified(records,"7") and product_ready else "LOCKED: qualified CONTACT_L2 required"
        elif action.key=="9":
            state="AVAILABLE: guarded release" if product_ready and pose_active in ("4","5","6","7","8") else "LOCKED: supported-product path required"
        elif action.key=="A":
            state="AVAILABLE" if product_ready and pose_active=="9" and release_l1_is_qualified(records) else "LOCKED: qualified RELEASE_L1 required"
        elif action.key=="B":
            state="AVAILABLE" if product_removed and pose_active=="A" and release_wide_is_qualified(records) else "LOCKED: X product removal required"
        else:
            state="LOCKED"
        if latched: state="BLOCKED: command latch HARD_BLOCKED"
        reporter.emit(f"[{action.key}] {action.label:<86} | {state}")
    p_state="DONE / PRODUCT PRESENT" if product_ready else ("AVAILABLE" if pose_active=="4" and opening_is_qualified(records,"4") else "LOCKED")
    x_state="DONE" if product_removed else ("AVAILABLE" if product_ready and pose_active=="A" and release_wide_is_qualified(records) else "LOCKED")
    reporter.emit(f"[P] Confirm product POSITIONED + SUPPORTED + HANDS CLEAR (no command) | {p_state}")
    reporter.emit(f"[X] Confirm product REMOVED + HANDS CLEAR (no command)               | {x_state}")
    reporter.emit("[S] Show live characterization summary (no command)")
    reporter.emit("[0] Finish session and write outputs")
    reporter.emit(f"active pose : {pose_active or 'NONE / captured baseline expected'}")
    reporter.emit(f"product checkpoint : ready={product_ready}, removed={product_removed}")
    reporter.emit("motion mode : INTERACTIVE; each action requires its exact token (no launch flag)")
    reporter.emit(f"command latch: {'HARD_BLOCKED' if latched else 'READY'}")

def read_menu_choice(prompt: str = "select> ") -> Optional[str]:
    try: return input(prompt)
    except (EOFError, KeyboardInterrupt): return None

class FakeJointState:
    def __init__(self) -> None: self.position = 0.0
class FakeJointStates:
    def __init__(self) -> None: self.group = ""; self.states: List[FakeJointState] = []; self.nums = 0
class FakeGDKRes: kSuccess = 0
class FakeGDK:
    JointState = FakeJointState; JointStates = FakeJointStates; GDKRes = FakeGDKRes
class FakeVector3:
    def __init__(self, x: float=0.0, y: float=0.0, z: float=0.0) -> None: self.x=x; self.y=y; self.z=z
    def __iter__(self) -> Any: raise TypeError("non-iterable pybind fixture")
class FakeTwist:
    def __init__(self) -> None: self.linear=FakeVector3(); self.angular=FakeVector3()
class FakeMotionStatus:
    def __init__(self, mode: int=1, control_mode: int=3) -> None:
        self.mode=mode; self.control_mode=control_mode; self.error_code=0; self.error_msg=""
        self.frame_names=["arm_l_end_link", "arm_r_end_link"]; self.twists=[FakeTwist(), FakeTwist()]
        self.collision_pairs_1=[]; self.collision_pairs_2=[]
class FakeRobot:
    def __init__(self, state: Mapping[str, Any], mode: int=1, control_mode: int=3) -> None:
        self.state=copy.deepcopy(state); self.motion_status=FakeMotionStatus(mode, control_mode)
        self.command_target: Optional[List[float]]=None; self.transmit_count=0; self.response_gain=0.75
        self.initial_read_failure=True
    def get_end_state(self) -> Mapping[str, Any]:
        if self.initial_read_failure:
            self.initial_read_failure=False; raise RuntimeError("simulated initial DDS delay")
        if self.command_target is not None:
            for index, target in enumerate(self.command_target):
                state=self.state["right_end_state"]["end_states"][index]
                before=float(state["position"]); after=before+self.response_gain*(target-before)
                if abs(target-after)<1e-7: after=target
                state["position"]=after; state["velocity"]=(after-before)/0.01
        return copy.deepcopy(self.state)
    def get_motion_control_status(self) -> FakeMotionStatus: return copy.deepcopy(self.motion_status)
    def move_ee_pos(self, payload: Any) -> int:
        self.transmit_count += 1; self.command_target=payload_positions(payload); return 0


def nominal_fake_state() -> Dict[str, Any]:
    positions=[0.100000000,-0.800000000,0.400000000,-0.080000000,
               0.750000000,0.780000000,0.080000000,0.760000000,0.080000000,0.770000000]
    states=[{"id":i,"enable":True,"position":p,"velocity":0.0,"effort":0.0,"err_code":0}
            for i,p in enumerate(positions)]
    raw_names=list(EXPECTED_NAMES); raw_names[4]=raw_names[4]+" "
    return {"left_end_state":{"controlled":True,"type":1,"names":[],"end_states":[]},
            "right_end_state":{"controlled":True,"type":1,"names":raw_names,"end_states":states}}


def snapshot_from_state(state: Mapping[str, Any], prefix: str="test") -> Tuple[Snapshot, GateResult]:
    gates=GateResult(); snapshot=extract_snapshot(state,gates,prefix)
    if snapshot is None: raise RuntimeError("fixture snapshot unavailable")
    return snapshot,gates


def validate_fake_state(state: Mapping[str, Any], action: Action) -> bool:
    captured,gates=snapshot_from_state(state)
    live_state=copy.deepcopy(state)
    if not action.is_restore:
        for index,offset in enumerate(ACTION_ALLOWED_START_OFFSETS_RAD[action.key][0]):
            live_state["right_end_state"]["end_states"][index]["position"] += offset
    live,_=snapshot_from_state(live_state,"live")
    target=build_target_positions(captured.positions,action)
    validate_target(captured.positions,target,action,gates,"test")
    validate_live_start(captured,live,target,action,gates,"test")
    return gates.passed


def simulate_action(action: Action, reporter: Reporter, response_gain: float=0.75,
                    start_offsets: Optional[Sequence[float]]=None) -> Tuple[bool, ActionRecord]:
    state=nominal_fake_state(); captured,_=snapshot_from_state(state,"captured")
    if start_offsets is not None:
        for index,offset in enumerate(start_offsets):
            state["right_end_state"]["end_states"][index]["position"] += float(offset)
    robot=FakeRobot(state); robot.response_gain=response_gain; gates=GateResult()
    value,_=get_end_state_with_retry(robot,3,0.0); live=extract_snapshot(value,gates,"self-test")
    validate_motion_status(robot,gates,"self-test")
    if live is None: raise RuntimeError("fake live snapshot unavailable")
    target=build_target_positions(captured.positions,action)
    validate_target(captured.positions,target,action,gates,"self-test")
    validate_live_start(captured,live,target,action,gates,"self-test")
    payload=build_payload(FakeGDK,target); validate_payload(payload,target,gates,"self-test")
    if not gates.passed: raise RuntimeError("fake gates failed")
    start=time.monotonic(); result=transmit_once(robot,payload)
    samples=collect_response_samples(robot,live.positions,target,action,0.12,0.25,0.01,reporter,start)
    metrics=calculate_action_metrics(action,samples,live.positions,target)
    record=ActionRecord(sequence=1,action=action,transmitted=True,
                        api_accepted=result_is_success(FakeGDK,result),metrics=metrics,
                        samples=samples,initial_positions=list(live.positions),target_positions=list(target),
                        gate_disposition="PASS",result=metrics.result,detail=metrics.detail)
    expected="PASS" if response_gain>0.0 else "NO_RESPONSE"
    return record.api_accepted and metrics.result==expected and robot.transmit_count==1,record


def run_self_test(reporter: Reporter) -> bool:
    reporter.section("[SELF-TEST: MOCKS ONLY - NO REAL GDK]")
    tests: List[Tuple[str,bool,str]]=[]; records: List[ActionRecord]=[]
    start=ZERO_OFFSETS
    observations={"2":"VISIBLE_SAFE_OPENING","3":"VISIBLE_SAFE_OPENING","4":"VISIBLE_SAFE_OPENING",
                  "5":"EXPECTED_CLOSING_WITH_CLEARANCE","6":"NO_CONTACT_OBSERVED",
                  "7":"GENTLE_EVEN_CONTACT","8":"STABLE_EVEN_SUPPORTED_CANDIDATE",
                  "9":"RELEASE_L1_CONFIRMED","A":"RELEASE_WIDE_CONFIRMED","B":"RETURN_OPEN_L1_CONFIRMED"}
    for key in ("2","3","4","5","6","7","8","9","A","B"):
        ok,record=simulate_action(ACTION_BY_SELECTION[key],reporter,start_offsets=start)
        record.operator_visibility=observations[key]; records.append(record)
        tests.append((f"{key} staged transition",ok,record.detail)); start=ACTION_BY_SELECTION[key].offsets_rad
    tests.append(("opening levels qualify",all(opening_is_qualified(records,k) for k in ("2","3","4")),""))
    tests.append(("pregrasp qualifies",pregrasp_is_qualified(records),""))
    tests.append(("contact stages qualify",all(contact_is_qualified(records,k) for k in ("6","7")),""))
    tests.append(("release L1 qualifies",release_l1_is_qualified(records),""))
    tests.append(("release wide qualifies",release_wide_is_qualified(records),""))
    tests.append(("return OPEN qualifies",return_open_is_qualified(records),""))
    no_ok,no_response=simulate_action(ACTION_BY_SELECTION["6"],reporter,response_gain=0.0,start_offsets=ACTION_BY_SELECTION["5"].offsets_rad)
    tests.append(("clean no-response classification",no_ok,no_response.result))
    tests.append(("ten unique experimental actions",len(EXPERIMENTAL_ACTIONS)==10 and len({a.key for a in EXPERIMENTAL_ACTIONS})==10,""))
    tests.append(("one restore action",RESTORE_ACTION.is_restore and RESTORE_ACTION.key=="R",""))
    tests.append(("all pose offsets bounded",all(max(abs(v) for v in a.offsets_rad)<=0.120+1e-12 for a in EXPERIMENTAL_ACTIONS),""))
    tests.append(("all command graph steps <= cap",all(
        max(abs(ACTION_BY_SELECTION[key].offsets_rad[i]-start_offsets[i]) for i in range(EXPECTED_COUNT)) <= MAX_POSE_COMMAND_COMPONENT_RAD+1e-12
        for key,allowed in ACTION_ALLOWED_START_OFFSETS_RAD.items() for start_offsets in allowed),""))
    tests.append(("release accepts all supported-product stages",len(ACTION_ALLOWED_START_OFFSETS_RAD["9"])==5,""))
    tests.append(("Fresh hard stop remains evidence-derived",NON_TARGET_EVIDENCE_MAX_RAD < NON_TARGET_HARD_STOP_RAD <= 0.008,""))
    tests.append(("all experimental actions isolate four PIPs",all(set(a.controlled_indices)==set(PIP_INDICES) for a in EXPERIMENTAL_ACTIONS),""))
    tests.append(("grasp candidate limit-safe in nominal state",validate_fake_state(nominal_fake_state(),ACTION_BY_SELECTION["8"]),""))
    tests.append(("exact pose token accepted",confirmation_matches(ACTIONS[0].token,ACTIONS[0]),""))
    tests.append(("wrong action token rejected",not confirmation_matches(ACTIONS[1].token,ACTIONS[0]),""))
    tests.append(("whitespace token rejected",not confirmation_matches(" "+ACTIONS[0].token,ACTIONS[0]),""))
    tests.append(("all targets pass official limits",all(validate_fake_state(nominal_fake_state(),a) for a in ACTIONS),""))
    wrong=nominal_fake_state(); wrong["right_end_state"]["names"][4],wrong["right_end_state"]["names"][5]=wrong["right_end_state"]["names"][5],wrong["right_end_state"]["names"][4]
    _,wrong_g=snapshot_from_state(wrong); tests.append(("wrong joint order rejected",not wrong_g.passed,""))
    whitespace=nominal_fake_state(); _,whitespace_g=snapshot_from_state(whitespace)
    tests.append(("known trailing whitespace normalized safely",whitespace_g.passed,""))
    duplicate=nominal_fake_state(); duplicate["right_end_state"]["names"][5]=duplicate["right_end_state"]["names"][4].strip()+" "
    _,duplicate_g=snapshot_from_state(duplicate); tests.append(("duplicate normalized name rejected",not duplicate_g.passed,""))
    moving=nominal_fake_state(); moving["right_end_state"]["end_states"][4]["velocity"]=0.2
    _,moving_g=snapshot_from_state(moving); tests.append(("moving hand rejected",not moving_g.passed,""))
    unhealthy=nominal_fake_state(); unhealthy["right_end_state"]["end_states"][4]["err_code"]=7
    _,unhealthy_g=snapshot_from_state(unhealthy); tests.append(("joint error rejected",not unhealthy_g.passed,""))
    planning=FakeRobot(nominal_fake_state(),mode=2); g=GateResult(); validate_motion_status(planning,g,"test")
    tests.append(("planning mode rejected",not g.passed,""))
    collision=FakeRobot(nominal_fake_state()); collision.motion_status.collision_pairs_1=["a/b"]; g=GateResult(); validate_motion_status(collision,g,"test")
    tests.append(("collision rejected",not g.passed,""))
    with tempfile.TemporaryDirectory() as td:
        trace=Path(td)/"trace.csv"; summary=Path(td)/"summary.csv"; poses=Path(td)/"poses.csv"
        rows=records+[no_response]; write_trace_csv(trace,rows); write_summary_csv(summary,rows); write_pose_csv(poses,rows)
        trace_cols=len(next(csv.reader(trace.open(encoding="utf-8"))))
        summary_cols=len(next(csv.reader(summary.open(encoding="utf-8"))))
        pose_rows=list(csv.reader(poses.open(encoding="utf-8")))
        tests.append(("trace CSV schema",trace_cols==47,f"columns={trace_cols}"))
        tests.append(("summary CSV schema",summary_cols==22,f"columns={summary_cols}"))
        tests.append(("pose CSV schema and coverage",len(pose_rows)==len(ACTIONS)+1 and len(pose_rows[0])==10,f"rows={len(pose_rows)}"))
    reporter.section("[SELF-TEST MATRIX]")
    for name,passed,detail in tests: reporter.emit(f"{'PASS' if passed else 'FAIL':4} | {name} | {detail}")
    overall=all(p for _,p,_ in tests); reporter.emit(f"self-test overall : {'PASS' if overall else 'FAIL'}")
    reporter.emit("real GDK imported : NO"); reporter.emit("real robot commanded : NO")
    return overall

def parse_args(argv: Optional[Sequence[str]]=None) -> argparse.Namespace:
    parser=argparse.ArgumentParser(description="Interactive RIGHT O10 product grasp-pose range characterization; run with no arguments.")
    parser.add_argument("--retries",type=int,default=DEFAULT_RETRIES)
    parser.add_argument("--retry-interval",type=float,default=DEFAULT_RETRY_INTERVAL_SECONDS)
    parser.add_argument("--countdown",type=int,default=DEFAULT_COUNTDOWN_SECONDS)
    parser.add_argument("--min-sample-seconds",type=float,default=DEFAULT_MIN_SAMPLE_SECONDS)
    parser.add_argument("--max-sample-seconds",type=float,default=DEFAULT_MAX_SAMPLE_SECONDS)
    parser.add_argument("--sample-interval",type=float,default=DEFAULT_SAMPLE_INTERVAL_SECONDS)
    parser.add_argument("--gdk-env",default=str(DEFAULT_GDK_ENV)); parser.add_argument("--skip-env-bootstrap",action="store_true")
    parser.add_argument("--report-dir",default=None); parser.add_argument("--no-report",action="store_true")
    parser.add_argument("--self-test",action="store_true",help="Mocks only; never import real GDK")
    args=parser.parse_args(argv)
    if not 1<=args.retries<=100: parser.error("--retries must be in [1,100]")
    if not 0<=args.retry_interval<=60: parser.error("--retry-interval must be in [0,60]")
    if not 0<=args.countdown<=30: parser.error("--countdown must be in [0,30]")
    if args.countdown<3 and not args.self_test: parser.error("--countdown must be >=3 for real execution")
    if not 0.5<=args.min_sample_seconds<=10: parser.error("--min-sample-seconds must be in [0.5,10]")
    if not args.min_sample_seconds<=args.max_sample_seconds<=15: parser.error("max sample must be >= min and <=15")
    if not 0.02<=args.sample_interval<=0.5: parser.error("--sample-interval must be in [0.02,0.5]")
    if int(args.min_sample_seconds/args.sample_interval)<MIN_RESPONSE_SAMPLES: parser.error("minimum window permits too few samples")
    return args

def execute_action(robot: Any, gdk: Any, action: Action, captured: Snapshot,
                   sequence: int, args: argparse.Namespace, reporter: Reporter,
                   command_count: int) -> Tuple[ActionRecord, bool, int]:
    record=ActionRecord(sequence,action); reporter.section(f"[ACTION START {action.action_id}]")
    gates=GateResult(); value,_=get_end_state_with_retry(robot,args.retries,args.retry_interval,reporter,"live")
    live=extract_snapshot(value,gates,"live"); validate_motion_status(robot,gates,"live")
    if live is None: raise RuntimeError("live snapshot unavailable")
    target=build_target_positions(captured.positions,action)
    validate_target(captured.positions,target,action,gates,"candidate")
    validate_live_start(captured,live,target,action,gates,"candidate")
    payload=build_payload(gdk,target); validate_payload(payload,target,gates,"candidate")
    emit_snapshot(live,target,action,reporter,"[LIVE + FIXED CANDIDATE TARGET]")
    emit_checks(gates,reporter,"[PRE-EXECUTION SAFETY GATES]")
    if not gates.passed:
        record.gate_disposition=gate_disposition(gates); record.result=record.gate_disposition
        record.detail=f"pre-execution gates failed ({record.gate_disposition})"
        return record,record.gate_disposition=="HARD_BLOCK",command_count
    max_command=max(abs(target[i]-live.positions[i]) for i in range(EXPECTED_COUNT))
    if action.is_restore and max_command <= RESTORE_NOOP_TOLERANCE_RAD:
        record.gate_disposition="PASS"; record.result="ALREADY_BASELINE"
        record.detail=f"restore not transmitted; max command {max_command:.12f} rad <= no-op tolerance"
        reporter.emit(record.detail); return record,False,command_count
    if not request_confirmation(action,reporter):
        record.result="SAFE_CANCEL"; record.detail="exact pose token not accepted"; return record,False,command_count
    countdown(args.countdown,reporter)
    fresh_gates=GateResult(); fresh_value,_=get_end_state_with_retry(robot,args.retries,args.retry_interval,reporter,"fresh")
    fresh=extract_snapshot(fresh_value,fresh_gates,"fresh"); validate_motion_status(robot,fresh_gates,"fresh")
    if fresh is None: raise RuntimeError("fresh snapshot unavailable")
    fresh_drift=snapshots_fresh(live,fresh,action,fresh_gates)
    record.fresh_target_max_drift_rad=fresh_drift.target_max_drift_rad
    record.fresh_target_max_joint_index=fresh_drift.target_max_joint_index
    record.fresh_non_target_max_drift_rad=fresh_drift.non_target_max_drift_rad
    record.fresh_non_target_max_joint_index=fresh_drift.non_target_max_joint_index
    validate_target(captured.positions,target,action,fresh_gates,"fresh")
    validate_live_start(captured,fresh,target,action,fresh_gates,"fresh")
    fresh_payload=build_payload(gdk,target); validate_payload(fresh_payload,target,fresh_gates,"fresh")
    emit_snapshot(fresh,target,action,reporter,"[FRESH FIXED TARGET TO BE TRANSMITTED]")
    emit_checks(fresh_gates,reporter,"[FINAL TRANSMISSION GATES]")
    if not fresh_gates.passed:
        record.gate_disposition=gate_disposition(fresh_gates); record.result=record.gate_disposition
        record.detail=f"final fresh-state gates failed ({record.gate_disposition})"
        if record.gate_disposition=="SOFT_BLOCK":
            reporter.emit("Soft block: no command sent; retry only after conditions stabilize.")
        return record,record.gate_disposition=="HARD_BLOCK",command_count
    record.gate_disposition="PASS"
    if command_count>=MAX_COMMANDS_PER_PROCESS: raise RuntimeError("process command budget exhausted")
    reporter.section("[ONE CONTROL TRANSMISSION]"); reporter.emit("Calling move_ee_pos exactly once for this action ...")
    command_start=time.monotonic(); record.transmitted=True; command_count+=1
    result=transmit_once(robot,fresh_payload); duration=time.monotonic()-command_start
    record.api_accepted=result_is_success(gdk,result); reporter.emit(f"API return : {result!r}")
    reporter.emit(f"API duration : {duration:.6f} s"); reporter.emit(f"API accepted : {'PASS' if record.api_accepted else 'FAIL'}")
    record.initial_positions=list(fresh.positions); record.target_positions=list(target)
    if not record.api_accepted:
        record.result="API_FAIL"; record.detail=f"move_ee_pos returned {result!r}"; return record,True,command_count
    reporter.section("[ADAPTIVE POST-COMMAND READ-ONLY SAMPLING]")
    record.samples=collect_response_samples(robot,fresh.positions,target,action,args.min_sample_seconds,
                                            args.max_sample_seconds,args.sample_interval,reporter,command_start)
    try:
        record.metrics=calculate_action_metrics(action,record.samples,fresh.positions,target)
        record.result=record.metrics.result; record.detail=record.metrics.detail; emit_action_metrics(record.metrics,reporter)
    except Exception as exc:
        record.result="DATA_FAIL"; record.detail=short_exception(exc); reporter.emit(f"metrics failed: {record.detail}")
    if action.is_restore and record.result not in HARD_RESULT_STATES:
        restore_error = final_restore_baseline_error(record, captured)
        record.restore_max_baseline_error_rad = restore_error
        if restore_error is not None:
            reporter.emit(f"restore final max baseline error : {restore_error:.12f} rad; acceptance<={RESTORE_BASELINE_ACCEPT_TOLERANCE_RAD:.12f}")
        if restore_error is not None and restore_error <= RESTORE_BASELINE_ACCEPT_TOLERANCE_RAD:
            raw_result = record.result
            raw_detail = record.detail
            record.result = "BASELINE_RECOVERED"
            record.detail = (f"all ten final joints within {RESTORE_BASELINE_ACCEPT_TOLERANCE_RAD:.6f} rad of baseline; "
                             f"raw response={raw_result}: {raw_detail}")
    elif not action.is_restore and record.result not in HARD_RESULT_STATES:
        record.operator_visibility = request_visibility_observation(action, reporter)
    post=GateResult(); validate_motion_status(robot,post,"post-command"); emit_checks(post,reporter,"[POST-COMMAND STATUS]")
    if not post.passed:
        record.result="HEALTH_FAIL"; record.detail=(record.detail+"; " if record.detail else "")+"post-command status failed"
    latched=record.result in HARD_RESULT_STATES
    if record.result in ("NO_RESPONSE", "PARTIAL_RESPONSE"):
        reporter.emit("Characterization result retained; restore remains required before another pose.")
    reporter.emit(f"action verdict : {record.result}; command latch={'HARD_BLOCKED' if latched else 'READY'}")
    return record,latched,command_count

def perform_read_only_capture(robot: Any, captured: Snapshot, args: argparse.Namespace,
                              reporter: Reporter) -> str:
    reporter.section("[CURRENT HOLD / READ-ONLY COMPARISON]"); gates=GateResult()
    value,_=get_end_state_with_retry(robot,args.retries,args.retry_interval,reporter,"read-only")
    snapshot=extract_snapshot(value,gates,"read-only"); validate_motion_status(robot,gates,"read-only")
    emit_checks(gates,reporter,"[READ-ONLY GATES]")
    if snapshot:
        reporter.emit("idx | joint name | captured(rad) | live(rad) | drift(rad) | velocity(rad/s)")
        for i,name in enumerate(snapshot.names):
            drift=snapshot.positions[i]-captured.positions[i]
            reporter.emit(f"{i:>3} | {name} | {captured.positions[i]:+.12f} | {snapshot.positions[i]:+.12f} | {drift:+.12f} | {snapshot.velocities[i]:+.9f}")
    disposition=gate_disposition(gates); reporter.emit(f"read-only disposition: {disposition}")
    return disposition


def capture_session_baseline(robot: Any, args: argparse.Namespace,
                             reporter: Reporter) -> Tuple[Optional[Snapshot], str]:
    reporter.section("[IMMUTABLE SESSION BASELINE CAPTURE - READ ONLY]"); gates=GateResult()
    value,_=get_end_state_with_retry(robot,args.retries,args.retry_interval,reporter,"capture")
    snapshot=extract_snapshot(value,gates,"capture"); validate_motion_status(robot,gates,"capture")
    emit_checks(gates,reporter,"[BASELINE CAPTURE GATES]")
    if snapshot:
        reporter.emit("idx | joint name                              | captured position(rad)")
        for i,name in enumerate(snapshot.names): reporter.emit(f"{i:>3} | {name:<39} | {snapshot.positions[i]:+.12f}")
    disposition=gate_disposition(gates); reporter.emit(f"baseline capture disposition: {disposition}")
    return (snapshot if gates.passed else None), disposition

def emit_session_summary(records: Sequence[ActionRecord],command_count: int,latched: bool,
                         initialized: bool,released: bool,pose_active: Optional[str],
                         reporter: Reporter) -> None:
    reporter.section("91 v5 SESSION SUMMARY")
    reporter.emit(f"commands transmitted : {command_count}/{MAX_COMMANDS_PER_PROCESS}")
    reporter.emit("automatic commands/return : NONE")
    reporter.emit(f"active pose at finish : {pose_active or 'NONE'}")
    reporter.emit(f"command latch final : {'HARD_BLOCKED' if latched else 'READY'}")
    reporter.emit(f"GDK initialized/released : {'PASS' if initialized else 'FAIL'} / {'PASS' if released else 'FAIL'}")
    reporter.emit("seq | action | transmitted | API | visibility | result | detail")
    for r in records:
        reporter.emit(f"{r.sequence:>3} | {r.action.action_id:<30} | {str(r.transmitted):<11} | "
                      f"{str(r.api_accepted):<5} | {r.operator_visibility:<20} | {r.result:<20} | {r.detail}")
    if not records: reporter.emit("No pose action selected.")
    emit_pose_summary(reporter,records)

def main(argv: Optional[Sequence[str]]=None) -> int:
    args=parse_args(argv); reporter=Reporter(); script=Path(__file__).resolve()
    reporter.section(PROGRAM_NAME); reporter.emit(f"script      : {script}")
    reporter.emit(f"timestamp   : {datetime.now().isoformat(timespec='seconds')}")
    reporter.emit(f"mode        : {'SELF-TEST' if args.self_test else 'INTERACTIVE'}")
    reporter.emit("scope       : WIDE_OPEN L1/L2/L3 -> supported-product PREGRASP/CONTACT/GRASP candidate -> staged release -> restore")
    reporter.emit("operator    : explicitly confirms every motion and both product-handling checkpoints")
    reporter.emit("motion arm  : INTERACTIVE BY EXACT PER-ACTION TOKEN; no launch flag")
    reporter.emit("pose status : grasp-pose characterization only; no force, retention, lift, payload, or production-grasp claim")
    reporter.emit(f"start policy: strict tolerance<={BASELINE_START_TOLERANCE_RAD:.6f} rad; release tolerance<={RELEASE_START_TOLERANCE_RAD:.6f} rad")
    reporter.emit(f"command caps: pose step<={MAX_POSE_COMMAND_COMPONENT_RAD:.6f} rad; restore<={MAX_RESTORE_COMMAND_COMPONENT_RAD:.6f} rad")
    reporter.emit(f"sampling    : adaptive {args.min_sample_seconds:.2f}-{args.max_sample_seconds:.2f}s @ {args.sample_interval:.3f}s")
    reporter.emit(f"SDK truth   : {SDK_DOCUMENT_NAME} | SHA256 {SDK_DOCUMENT_SHA256}")
    reporter.section("[SOURCE CONTROL-PATH AUDIT]"); audit_ok,errors,digest=audit_source(script)
    reporter.emit(f"status : {'PASS' if audit_ok else 'FAIL'}"); reporter.emit(f"source SHA256 : {digest}")
    for error in errors: reporter.emit(" - "+error)
    if audit_ok:
        reporter.emit("One explicit robot.move_ee_pos(payload) call site; no other control API calls.")
        reporter.emit(f"Runtime: no startup motion; one non-retried call per exact token; {MAX_COMMANDS_PER_PROCESS}-command total budget.")
    if not audit_ok: return 2
    report_path,trace_path,summary_path,pose_path=make_paths(args.report_dir)
    if args.self_test:
        success=run_self_test(reporter)
        if not args.no_report:
            report_path.parent.mkdir(parents=True,exist_ok=True); reporter.emit(f"Report path: {report_path}"); reporter.write(report_path)
        return 0 if success else 1
    gdk=None; robot=None; initialized=False; released=False; records: List[ActionRecord]=[]
    executed: Set[str]=set(); command_count=0; latched=False; errors_runtime: List[str]=[]
    pose_active: Optional[str]=None; captured: Optional[Snapshot]=None
    product_ready=False; product_removed=False
    try:
        gdk=import_gdk_or_restart(args,reporter); reporter.section("[LIVE GDK SESSION]")
        init_result=gdk.gdk_init(); initialized=result_is_success(gdk,init_result)
        reporter.emit(f"GDK initialized : {'PASS' if initialized else 'FAIL'} ({init_result!r})")
        if not initialized: raise RuntimeError(f"gdk_init returned {init_result!r}")
        robot=gdk.Robot(); reporter.emit(f"Robot created : PASS ({type_name(robot)})")
        captured,capture_disposition=capture_session_baseline(robot,args,reporter)
        if captured is None: raise RuntimeError(f"immutable baseline capture failed ({capture_disposition})")
        while True:
            emit_menu(reporter,executed,latched,pose_active,records,product_ready,product_removed)
            choice=read_menu_choice()
            if choice is None: reporter.emit("Input ended; session finish selected."); break
            choice=choice.strip().upper()
            if choice=="0":
                if pose_active is not None or product_ready:
                    reporter.emit("A pose/product state remains active; complete guarded release/removal/return/restore before finish."); continue
                reporter.emit("Session finish selected."); break
            if choice=="1":
                disposition=perform_read_only_capture(robot,captured,args,reporter)
                if disposition=="HARD_BLOCK": latched=True; reporter.emit("Read-only hard failure; later commands blocked.")
                continue
            if choice=="S": emit_pose_summary(reporter,records); continue
            if choice=="P":
                if pose_active!="4" or not opening_is_qualified(records,"4") or product_ready:
                    reporter.emit("Product checkpoint locked: qualified WIDE_OPEN_L3 must be active."); continue
                accepted=request_manual_checkpoint(
                    "PRODUCT_POSITIONED_SUPPORTED_HANDS_CLEAR",
                    "[PRODUCT POSITION CHECKPOINT - NO ROBOT COMMAND]",
                    ("Keep the product supported by the table or fixture throughout all closing stages.",
                     "Center the product within the wide opening without preloading any finger.",
                     "Remove both hands from the workspace and keep emergency stop available."),reporter)
                if accepted: product_ready=True; product_removed=False
                continue
            if choice=="X":
                if pose_active!="A" or not release_wide_is_qualified(records) or not product_ready:
                    reporter.emit("Removal checkpoint locked: qualified RELEASE_WIDE_L3 is required."); continue
                accepted=request_manual_checkpoint(
                    "PRODUCT_REMOVED_HANDS_CLEAR",
                    "[PRODUCT REMOVAL CHECKPOINT - NO ROBOT COMMAND]",
                    ("Verify the product remains externally supported and fingers are at RELEASE_WIDE_L3.",
                     "Remove the product without moving the robot or forcing any finger.",
                     "Remove both hands from the workspace before accepting this checkpoint."),reporter)
                if accepted: product_ready=False; product_removed=True
                continue
            action=ACTION_BY_SELECTION.get(choice)
            if action is None: reporter.emit("Invalid menu choice; no command sent."); continue
            if latched: reporter.emit("Command latch is HARD_BLOCKED; no later action can execute in this process."); continue
            if command_count>=MAX_COMMANDS_PER_PROCESS: reporter.emit("Command budget exhausted; no command sent."); latched=True; continue
            if action.is_restore:
                if pose_active is None: reporter.emit("No experimental pose is active; restore is not needed."); continue
                if product_ready or pose_active in ("5","6","7","8","9","A"):
                    reporter.emit("RESTORE BLOCKED: complete staged release and remove product first."); continue
                if pose_active=="B" and not return_open_is_qualified(records):
                    reporter.emit("RESTORE BLOCKED: qualified B return required."); continue
                if pose_active not in ("2","3","4","B"):
                    reporter.emit("RESTORE BLOCKED: current state is not on an approved restore path."); continue
            else:
                if action.key in executed: reporter.emit("This experimental action already ran once; repeat blocked."); continue
                allowed=False
                if action.key=="2": allowed=pose_active is None
                elif action.key=="3": allowed=pose_active=="2" and opening_is_qualified(records,"2")
                elif action.key=="4": allowed=pose_active=="3" and opening_is_qualified(records,"3")
                elif action.key=="5": allowed=pose_active=="4" and opening_is_qualified(records,"4") and product_ready
                elif action.key=="6": allowed=pose_active=="5" and pregrasp_is_qualified(records) and product_ready
                elif action.key=="7": allowed=pose_active=="6" and contact_is_qualified(records,"6") and product_ready
                elif action.key=="8": allowed=pose_active=="7" and contact_is_qualified(records,"7") and product_ready
                elif action.key=="9": allowed=product_ready and pose_active in ("4","5","6","7","8")
                elif action.key=="A": allowed=product_ready and pose_active=="9" and release_l1_is_qualified(records)
                elif action.key=="B": allowed=product_removed and pose_active=="A" and release_wide_is_qualified(records)
                if not allowed: reporter.emit(f"{action.action_id} locked: required predecessor/checkpoint not qualified."); continue
            try:
                record,action_latched,command_count=execute_action(robot,gdk,action,captured,len(records)+1,args,reporter,command_count)
                records.append(record); latched=latched or action_latched
                if action.is_restore:
                    if record.result in ("ALREADY_BASELINE","PASS","BASELINE_RECOVERED"):
                        pose_active=None; product_removed=False
                elif record.transmitted:
                    executed.add(action.key); pose_active=action.key
            except KeyboardInterrupt:
                reporter.emit("Ctrl+C during action; command latch blocked."); latched=True; break
            except Exception as exc:
                message=short_exception(exc); errors_runtime.append(message); reporter.emit(f"action runtime error: {message}"); latched=True; break
    except KeyboardInterrupt:
        errors_runtime.append("KeyboardInterrupt: operator aborted"); reporter.emit("Operator aborted.")
    except Exception as exc:
        errors_runtime.append(short_exception(exc)); reporter.emit(f"runtime error: {errors_runtime[-1]}")
    finally:
        if initialized and gdk is not None:
            try:
                result=gdk.gdk_release(); released=result_is_success(gdk,result)
                reporter.emit(f"GDK released : {'PASS' if released else 'FAIL'} ({result!r})")
            except Exception as exc:
                errors_runtime.append("gdk_release: "+short_exception(exc)); reporter.emit(errors_runtime[-1])
    emit_session_summary(records,command_count,latched,initialized,released,pose_active,reporter)
    reporter.emit(f"product checkpoints final : ready={product_ready}, removed={product_removed}")
    for error in errors_runtime: reporter.emit(" - "+error)
    output_ok=True
    if not args.no_report:
        try:
            write_trace_csv(trace_path,records); write_summary_csv(summary_path,records); write_pose_csv(pose_path,records)
            reporter.emit(f"Trace CSV path: {trace_path}"); reporter.emit(f"Summary CSV path: {summary_path}")
            reporter.emit(f"Pose CSV path: {pose_path}")
            reporter.emit(f"Report path: {report_path}"); report_path.parent.mkdir(parents=True,exist_ok=True); reporter.write(report_path)
        except Exception as exc:
            reporter.emit(f"output write failed: {short_exception(exc)}"); output_ok=False
    session_safe=(initialized and released and not errors_runtime and output_ok and pose_active is None and not product_ready)
    if any(r.transmitted and r.result in HARD_RESULT_STATES for r in records): session_safe=False
    return 0 if session_safe else 1


if __name__ == "__main__":
    raise SystemExit(main())
