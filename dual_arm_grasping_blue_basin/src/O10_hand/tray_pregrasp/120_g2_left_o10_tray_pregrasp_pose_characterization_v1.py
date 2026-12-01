#!/usr/bin/python3.10
"""
120 v1 - G2 LEFT O10 tray-pregrasp pose characterization (GDK 4.1.5).

This PyCharm-direct interactive program starts only when the live LEFT O10 pose
matches the 119 session's recorded held PREGRASP_LEVEL_3 envelope. The immutable
session reference is the actual fully gated startup readback; every target is an
absolute ten-joint vector derived from that reference, never from the latest
readback.

The program provides two manually selected ladders:
  TRAY TRIAL (small cumulative geometry adjustments around verified 119 level 3)
    1  Trim the measured thumb-ABAD level-3 over-response (-0.0084375 rad)
    2  Add -0.010 rad thumb-roll trial
    3  Add +0.010 rad thumb-MCP trial
    4  Add -0.010 rad to all four PIPs for outside-clearance trial
    5  Return to the captured 119 level-3 reference (available before backoff)
  SAFE BACKOFF (nominal 0.050 rad steps derived from the held level-3 pose)
    6  Backoff to derived level 2
    7  Backoff to derived level 1
    8  Backoff to derived baseline

These are hand-pose characterization targets only. They do not move either arm,
do not close on a tray, do not claim a calibrated 8 mm rim clearance, and do not
prove collision-free contact. Keep the tray out of contact and visually inspect
the thumb-inside / four-fingers-outside geometry after every trial.

Safety properties:
* GDK 4.1.5 official left_tool 10-position payload and exact SDK joint order.
* Source AST permits one explicit robot.move_ee_pos(payload) call site and no
  other motion/control API call.
* Startup is read-only and motion is hard-blocked unless all ten live joints are
  within 0.020 rad of the exact 119 report's final held level-3 readback.
* Every command performs live health/stillness/concurrency gates, official-limit
  checks, exact token confirmation, countdown, Fresh State/Gate, one non-retried
  transmission, adaptive read-only sampling, and post-command health gates.
* Trial targets are cumulative but absolute from one immutable startup reference.
  Trial increments are at most 0.010 rad; return-to-reference is capped at 0.025
  rad; nominal backoff increments are 0.050 rad and live-to-target is capped at
  0.075 rad to allow only previously qualified residual response.
* Backoff is one-way and sequential: held level 3 -> derived level 2 -> level 1
  -> derived baseline. Returning to level 3 is blocked after backoff starts.
* Each non-reference target can transmit at most once per process. Total command
  budget is eight. No command is sent at startup, on menu display, or on exit.
* Invalid/read-error/outlier frames are retained in CSV but excluded from metrics.
* No set_control_mode(), joint_servo_control(), automatic return, automatic
  sequence, hidden command retry, arm command, or command at startup exists.

Evidence source: 119_g2_left_o10_thumb_finger_pregrasp_characterization_v1_report_20261130_162358.txt
GDK document truth source: GDK_SDK_4.1.5.md
SHA256: e952f9d0c383c468b7384c46274b12d3059827c2c95ecb0506082a48c49df90d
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

PROGRAM_NAME = "120 G2 LEFT O10 TRAY-PREGRASP POSE CHARACTERIZATION v1"
FILE_STEM = "120_g2_left_o10_tray_pregrasp_pose_characterization_v1"
SDK_DOCUMENT_NAME = "GDK_SDK_4.1.5.md"
SDK_DOCUMENT_SHA256 = "e952f9d0c383c468b7384c46274b12d3059827c2c95ecb0506082a48c49df90d"
EXPECTED_GROUP = "left_tool"
EXPECTED_COUNT = 10
REQUIRED_TARGET_LIMIT_MARGIN_RAD = 0.003
MAX_COMMANDS_PER_PROCESS = 8
DEFAULT_RETRIES = 10
DEFAULT_RETRY_INTERVAL_SECONDS = 0.5
DEFAULT_COUNTDOWN_SECONDS = 5
DEFAULT_MIN_SAMPLE_SECONDS = 1.25
DEFAULT_MAX_SAMPLE_SECONDS = 2.50
DEFAULT_SAMPLE_INTERVAL_SECONDS = 0.050
MIN_RESPONSE_SAMPLES = 12
MIN_COMPLETION_FRACTION = 0.20
MIN_LEVEL_ADVANCE_COMPLETION_FRACTION = 0.60
TARGET_TOLERANCE_RAD = 0.0075
ONSET_FRACTION = 0.10
RISE_LOW_FRACTION = 0.10
RISE_HIGH_FRACTION = 0.90
SETTLE_BAND_RAD = 0.004
SETTLE_CONSECUTIVE_SAMPLES = 5
STEADY_STATE_WINDOW_SAMPLES = 5
MAX_INVALID_SAMPLE_RATIO = 0.20
MAX_SAMPLE_JUMP_RAD = 0.050
HARD_RESULT_STATES = frozenset({"API_FAIL", "DATA_FAIL", "HEALTH_FAIL"})
TARGET_FRESHNESS_TOLERANCE_RAD = 0.003
NON_TARGET_MONITOR_THRESHOLD_RAD = 0.003
# Fresh-gate boundary retained from 116: do not relax it with larger
# post-command whole-hand drift evidence, which is a different phenomenon.
NON_TARGET_EVIDENCE_MAX_RAD = 0.007839355469
NON_TARGET_HARD_STOP_RAD = 0.008
MAX_LEVEL_STEP_COMPONENT_RAD = 0.075
MAX_RESTORE_COMMAND_COMPONENT_RAD = 0.025
# 117 v1's first restore left a maximum 0.007839355469 rad residual while the
# four commanded PIP joints had returned close to baseline. 116 already used
# 0.008 rad as the evidence-derived boundary above that observed value. Reuse
# that measured boundary here rather than inventing a tighter precision claim.
BASELINE_ACCEPTANCE_EVIDENCE_MAX_RAD = 0.007839355469
BASELINE_ACCEPTANCE_BAND_RAD = 0.008
POSE_NOOP_TOLERANCE_RAD = 0.001
TRANSITION_COMPONENT_EPSILON_RAD = 1e-9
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
BOOTSTRAP_MARKER = "AGIBOT_GDK_ENV_RESTARTED_FOR_120_V1"
STARTUP_REFERENCE_TOLERANCE_RAD = 0.020
THUMB_ABAD_LEVEL3_OVERSHOOT_RAD = 0.008437500000
# Exact live positions at the blocked 119 restore pre-check (report lines 1230-1239).
REFERENCE_119_LEVEL3_LIVE: Tuple[float, ...] = (
    -0.134526367, +1.084230957, -0.757460197, +0.116367187,
    +1.168877161, +1.284247585, -0.098281250, +1.257035656,
    -0.076398926, +1.299521022,
)

LEFT_O10_CONTRACT: Tuple[Tuple[str, float, float], ...] = (
    ("idx31_hand_l_thumb_roll_joint", -1.1213740444063567, 0.029670597283903602),
    ("idx32_hand_l_thumb_abad_joint", -0.04537856055185257, 1.642354826126664),
    ("idx33_hand_l_thumb_mcp_joint", -0.8415977653116657, 0.0),
    ("idx36_hand_l_index_abad_joint", 0.0, 0.16406094968746698),
    ("idx37_hand_l_index_pip_joint", 0.0, 1.4835298641951802),
    ("idx39_hand_l_middle_pip_joint", 0.0, 1.4835298641951802),
    ("idx41_hand_l_ring_abad_joint", -0.16929693744344995, 0.0),
    ("idx42_hand_l_ring_pip_joint", 0.0, 1.4835298641951802),
    ("idx44_hand_l_pinky_abad_joint", -0.1850049007113989, 0.0),
    ("idx45_hand_l_pinky_pip_joint", 0.0, 1.4835298641951802),
)
EXPECTED_NAMES: Tuple[str, ...] = tuple(row[0] for row in LEFT_O10_CONTRACT)
LIMITS: Dict[str, Tuple[float, float]] = {name: (lo, hi) for name, lo, hi in LEFT_O10_CONTRACT}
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
    direction: str
    level: int


def _offset_vector(changes: Mapping[int, float]) -> Tuple[float, ...]:
    values = [0.0] * EXPECTED_COUNT
    for index, value in changes.items():
        values[int(index)] = float(value)
    return tuple(values)


def _action(key: str, action_id: str, label: str,
            changes: Mapping[int, float], is_restore: bool=False,
            direction: str="RESTORE", level: int=0) -> Action:
    offsets = _offset_vector(changes)
    controlled = tuple(range(EXPECTED_COUNT)) if is_restore else tuple(
        index for index, value in enumerate(offsets) if value != 0.0
    )
    return Action(key, action_id, label, offsets, controlled, is_restore,
                  f"EXECUTE_120_{action_id}", direction, level)


THUMB_INDICES: Tuple[int, ...] = (0, 1, 2)
PIP_INDICES: Tuple[int, ...] = (4, 5, 7, 9)
PREGRASP_INDICES: Tuple[int, ...] = THUMB_INDICES + PIP_INDICES
ANCILLARY_INDICES: Tuple[int, ...] = tuple(
    i for i in range(EXPECTED_COUNT) if i not in PREGRASP_INDICES
)

ACTIONS: Tuple[Action, ...] = (
    _action("1", "TRAY_TRIAL_1_THUMB_ABAD_TRIM",
            "Tray trial 1: trim 119 level-3 thumb ABAD over-response by -0.0084375 rad",
            {1:-THUMB_ABAD_LEVEL3_OVERSHOOT_RAD}, direction="TRAY_TRIAL", level=1),
    _action("2", "TRAY_TRIAL_2_THUMB_ROLL",
            "Tray trial 2: retain ABAD trim and add thumb roll -0.010 rad",
            {0:-0.010, 1:-THUMB_ABAD_LEVEL3_OVERSHOOT_RAD}, direction="TRAY_TRIAL", level=2),
    _action("3", "TRAY_TRIAL_3_THUMB_MCP",
            "Tray trial 3: retain prior trims and add thumb MCP +0.010 rad",
            {0:-0.010, 1:-THUMB_ABAD_LEVEL3_OVERSHOOT_RAD, 2:+0.010},
            direction="TRAY_TRIAL", level=3),
    _action("4", "TRAY_TRIAL_4_FOUR_PIP_CLEARANCE",
            "Tray trial 4: retain thumb trial and open all four PIPs another -0.010 rad",
            {0:-0.010, 1:-THUMB_ABAD_LEVEL3_OVERSHOOT_RAD, 2:+0.010,
             4:-0.010, 5:-0.010, 7:-0.010, 9:-0.010},
            direction="TRAY_TRIAL", level=4),
    _action("5", "RETURN_119_LEVEL3_REFERENCE",
            "Return to immutable startup 119 level-3 reference before backoff",
            {}, is_restore=True),
    _action("6", "BACKOFF_TO_DERIVED_LEVEL_2",
            "Safe backoff 1/3: held level 3 -> derived level 2",
            {0:+0.050, 1:-0.050, 2:-0.025, 4:+0.050, 5:+0.050, 7:+0.050, 9:+0.050},
            direction="BACKOFF", level=1),
    _action("7", "BACKOFF_TO_DERIVED_LEVEL_1",
            "Safe backoff 2/3: derived level 2 -> derived level 1",
            {0:+0.100, 1:-0.100, 2:-0.050, 4:+0.100, 5:+0.100, 7:+0.100, 9:+0.100},
            direction="BACKOFF", level=2),
    _action("8", "BACKOFF_TO_DERIVED_BASELINE",
            "Safe backoff 3/3: derived level 1 -> baseline derived from 119 commands",
            {0:+0.150, 1:-0.150, 2:-0.075, 4:+0.150, 5:+0.150, 7:+0.150, 9:+0.150},
            direction="BACKOFF", level=3),
)
ACTION_BY_SELECTION: Dict[str, Action] = {action.key: action for action in ACTIONS}
EXPERIMENTAL_ACTIONS: Tuple[Action, ...] = tuple(a for a in ACTIONS if not a.is_restore)
RESTORE_ACTION: Action = ACTION_BY_SELECTION["5"]
QUALIFICATION_INDICES_BY_KEY: Dict[str, Tuple[int, ...]] = {
    "1": (1,),
    "2": (0,),
    "3": (2,),
    "4": PIP_INDICES,
    "6": PREGRASP_INDICES,
    "7": PREGRASP_INDICES,
    "8": PREGRASP_INDICES,
}

@dataclass
class Check:
    name: str
    passed: bool
    detail: str

@dataclass
class Snapshot:
    names: List[str]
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

@dataclass(frozen=True)
class BaselineAssessment:
    accepted: bool
    max_residual_rad: float
    max_joint_index: Optional[int]
    residuals_rad: Tuple[float, ...]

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

class Reporter:
    def __init__(self) -> None:
        self.lines: List[str] = []
    def emit(self, text: str = "") -> None:
        value = str(text)
        print(value, flush=True)
        self.lines.append(value)
    def emit_console(self, report_text: str, console_text: Optional[str]=None) -> None:
        """Keep full evidence in the report while presenting a concise console line."""
        full = str(report_text)
        print(str(console_text if console_text is not None else report_text), flush=True)
        self.lines.append(full)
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
            "119-bootstrap",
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
            left = read_field(value, "left_end_state")
            names = list(read_field(left, "names"))
            states = list(read_field(left, "end_states"))
            if not names or not states:
                raise RuntimeError(
                    f"left state not populated (names={len(names)}, states={len(states)})"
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
        left = read_field(end_state, "left_end_state")
        names = list(read_field(left, "names"))
        states = list(read_field(left, "end_states"))
        controlled = read_field(left, "controlled")
        end_type = read_field(left, "type", None)
    except Exception as exc:
        gates.add(f"{prefix} left state structure", False, short_exception(exc))
        return None

    gates.add(f"{prefix} controlled", controlled is True, f"controlled={controlled!r}")
    gates.add(f"{prefix} name count", len(names) == EXPECTED_COUNT, f"actual={len(names)}")
    gates.add(f"{prefix} state count", len(states) == EXPECTED_COUNT, f"actual={len(states)}")
    gates.add(
        f"{prefix} exact SDK joint order",
        tuple(names) == EXPECTED_NAMES,
        "exact" if tuple(names) == EXPECTED_NAMES else f"actual={names!r}",
    )
    gates.add(
        f"{prefix} no edge whitespace",
        all(isinstance(name, str) and name == name.strip() for name in names),
        "clean" if all(isinstance(name, str) and name == name.strip() for name in names) else repr(names),
    )
    gates.add(
        f"{prefix} no right-hand mix",
        all(isinstance(name, str) and "_hand_r_" not in name for name in names),
        "left-only",
    )
    gates.add(f"{prefix} unique names", len(set(names)) == len(names), f"unique={len(set(names))}")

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
        positions=positions,
        velocities=velocities,
        controlled=controlled is True,
        end_type=end_type,
        raw_states=states,
    )


def validate_motion_status(robot: Any, gates: GateResult, prefix: str) -> Any:
    """Validate the 119 mode/control-mode and physical-stillness contract.

    GDK 4.1.5 labels mode=1 as SERVO. On this G2, that is the stable normal
    controller state while the robot and O10 are physically still. It is not,
    by itself, evidence that a JointServoControl stream is active. Concurrency
    is instead excluded by this program's AST allow-list: the only control call
    is one explicit move_ee_pos(payload); no joint_servo_control call exists.

    The 119 gate requires stable mode=1, finite and still documented frame twists,
    error_code=0, empty collision lists, and a readable/stable control_mode whose
    value is one of the modes documented by GDK 4.1.5. The value is informational:
    119 does not require control_mode=1 and never calls set_control_mode(). A
    missing or undocumented control_mode fails closed. mode=2, undocumented motion
    modes, non-still frames, errors, and collisions are blocked. Left O10 physical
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
        "120 requires stable mode=1 while physical-stillness and source-concurrency gates pass",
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


def target_limit_availability(captured: Sequence[float], action: Action) -> Tuple[bool, str]:
    """Pre-compute whether a fixed level retains the official target margin."""
    if action.is_restore:
        return True, "captured level-3 reference"
    if len(captured) != EXPECTED_COUNT:
        return False, "captured vector unavailable"
    target = build_target_positions(captured, action)
    failures: List[str] = []
    margins: List[float] = []
    for index in action.controlled_indices:
        name, minimum, maximum = LEFT_O10_CONTRACT[index]
        value = float(target[index])
        margin = min(value - minimum, maximum - value)
        margins.append(margin)
        if not (minimum <= value <= maximum):
            failures.append(f"[{index}] outside official limit")
        elif margin < REQUIRED_TARGET_LIMIT_MARGIN_RAD:
            failures.append(f"[{index}] margin={margin:.6f} rad")
    if failures:
        return False, "; ".join(failures)
    return True, f"minimum target margin={min(margins):.6f} rad"


def ladder_availability(action: Action, captured: Sequence[float],
                        branch_active: Optional[str], completed_level: int,
                        executed: Set[str]) -> Tuple[bool, str]:
    limit_ok, limit_detail = target_limit_availability(captured, action)
    if not limit_ok:
        return False, f"LIMIT BLOCK: {limit_detail}"
    if action.is_restore:
        if branch_active == "BACKOFF":
            return False, "LOCKED: backoff is one-way; continue to derived baseline"
        return True, "return to startup level-3 reference; no-op if already inside band"
    if action.key in executed:
        return False, "DONE; one transmission per level per process"
    if branch_active is None:
        if action.level == 1:
            return True, limit_detail
        return False, "LOCKED: execute this direction's level 1 first"
    if branch_active != action.direction:
        return False, f"LOCKED: {branch_active} ladder active; return to reference first if permitted"
    if action.level == completed_level + 1:
        return True, limit_detail
    if action.level <= completed_level:
        return False, "DONE"
    return False, f"LOCKED: level {completed_level + 1} must qualify first"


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
    for index, (name, minimum, maximum) in enumerate(LEFT_O10_CONTRACT):
        value = float(target[index])
        if not minimum <= value <= maximum:
            limits_ok = False; failures.append(f"{name}={value} outside [{minimum}, {maximum}]")
    gates.add(f"{prefix} all targets within SDK limits", limits_ok,
              "all within limits" if limits_ok else "; ".join(failures))
    margin_indices = action.controlled_indices if action.controlled_indices else tuple(range(EXPECTED_COUNT))
    margins = []
    for index in margin_indices:
        name, minimum, maximum = LEFT_O10_CONTRACT[index]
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
    gates.add(f"{prefix} immutable baseline reference available", True,
              f"max_live_to_captured={max_baseline_drift:.12f} rad; "
              f"direct transition={'NO (restore)' if action.is_restore else 'YES after step gate'}")
    command_components = [abs(float(target[i]) - live.positions[i]) for i in range(EXPECTED_COUNT)]
    maximum = max(command_components)
    limit = MAX_RESTORE_COMMAND_COMPONENT_RAD if action.is_restore else MAX_LEVEL_STEP_COMPONENT_RAD
    gates.add(f"{prefix} maximum command step", maximum <= limit,
              f"max_component={maximum:.12f} rad; limit={limit:.12f} rad; components={command_components!r}")

def transition_indices(live: Sequence[float], target: Sequence[float]) -> Tuple[int, ...]:
    if len(live) != EXPECTED_COUNT or len(target) != EXPECTED_COUNT:
        return tuple()
    return tuple(
        i for i in range(EXPECTED_COUNT)
        if abs(float(target[i]) - float(live[i])) > TRANSITION_COMPONENT_EPSILON_RAD
    )

def assess_baseline(captured: Sequence[float], live: Sequence[float]) -> BaselineAssessment:
    if len(captured) != EXPECTED_COUNT or len(live) != EXPECTED_COUNT:
        return BaselineAssessment(False, float("inf"), None, tuple())
    residuals = tuple(abs(float(live[i]) - float(captured[i])) for i in range(EXPECTED_COUNT))
    index = max(range(EXPECTED_COUNT), key=lambda i: residuals[i])
    maximum = residuals[index]
    return BaselineAssessment(
        maximum <= BASELINE_ACCEPTANCE_BAND_RAD,
        maximum,
        index,
        residuals,
    )


def assess_baseline_subset(captured: Sequence[float], live: Sequence[float],
                           indices: Sequence[int]) -> BaselineAssessment:
    """Assess only a named joint subset while retaining all residuals for audit."""
    if len(captured) != EXPECTED_COUNT or len(live) != EXPECTED_COUNT:
        return BaselineAssessment(False, float("inf"), None, tuple())
    selected = tuple(int(i) for i in indices)
    if not selected:
        return BaselineAssessment(False, float("inf"), None, tuple())
    residuals = tuple(abs(float(live[i]) - float(captured[i])) for i in range(EXPECTED_COUNT))
    index = max(selected, key=lambda i: residuals[i])
    maximum = residuals[index]
    return BaselineAssessment(maximum <= BASELINE_ACCEPTANCE_BAND_RAD,
                              maximum, index, residuals)

def validate_startup_reference(snapshot: Snapshot, reporter: Reporter) -> bool:
    """Hard-block motion unless startup matches the exact held pose recorded by 119."""
    reporter.section("[STARTUP 119 LEVEL-3 REFERENCE GATE - READ ONLY]")
    if len(snapshot.positions) != EXPECTED_COUNT:
        reporter.emit("FAIL | startup vector unavailable")
        return False
    residuals = tuple(abs(float(snapshot.positions[i]) - REFERENCE_119_LEVEL3_LIVE[i])
                      for i in range(EXPECTED_COUNT))
    worst = max(range(EXPECTED_COUNT), key=lambda i: residuals[i])
    passed = all(value <= STARTUP_REFERENCE_TOLERANCE_RAD for value in residuals)
    reporter.emit(f"recorded 119 held pose : {list(REFERENCE_119_LEVEL3_LIVE)!r}")
    reporter.emit(f"live startup pose      : {list(snapshot.positions)!r}")
    reporter.emit(f"absolute residuals     : {list(residuals)!r}")
    reporter.emit(f"maximum residual      : {residuals[worst]:.12f} rad at [{worst}] {EXPECTED_NAMES[worst]}")
    reporter.emit(f"required per joint     : <= {STARTUP_REFERENCE_TOLERANCE_RAD:.12f} rad")
    reporter.emit(f"startup reference gate : {'PASS' if passed else 'HARD_BLOCK'}")
    if not passed:
        reporter.emit("No motion is allowed. This program is valid only for the held 119 level-3 state.")
    return passed


def emit_baseline_assessment(assessment: BaselineAssessment, reporter: Reporter,
                             title: str) -> None:
    reporter.section(title)
    name = (EXPECTED_NAMES[assessment.max_joint_index]
            if assessment.max_joint_index is not None else "unavailable")
    reporter.emit(f"acceptance band       : <= {BASELINE_ACCEPTANCE_BAND_RAD:.12f} rad on every joint")
    reporter.emit(f"evidence maximum      : {BASELINE_ACCEPTANCE_EVIDENCE_MAX_RAD:.12f} rad")
    reporter.emit(f"maximum residual      : {assessment.max_residual_rad:.12f} rad at "
                  f"[{assessment.max_joint_index}] {name}")
    reporter.emit(f"all residuals         : {list(assessment.residuals_rad)!r}")
    reporter.emit(f"baseline disposition  : {'ACCEPTED_NEAR_BASELINE' if assessment.accepted else 'OUTSIDE_BAND'}")


def emit_pregrasp_baseline_assessment(assessment: BaselineAssessment, reporter: Reporter,
                                 title: str) -> None:
    reporter.section(title)
    name = (EXPECTED_NAMES[assessment.max_joint_index]
            if assessment.max_joint_index is not None else "unavailable")
    reporter.emit(f"reference acceptance   : <= {BASELINE_ACCEPTANCE_BAND_RAD:.12f} rad on indices {PREGRASP_INDICES!r}")
    reporter.emit(f"intended-joint max residual : {assessment.max_residual_rad:.12f} rad at "
                  f"[{assessment.max_joint_index}] {name}")
    reporter.emit("intended-joint residuals    : " + repr([
        (i, assessment.residuals_rad[i]) for i in PREGRASP_INDICES
    ] if len(assessment.residuals_rad) == EXPECTED_COUNT else []))
    reporter.emit(f"level-3 reference state: {'LEVEL3_REFERENCE_RESTORED' if assessment.accepted else 'LEVEL3_REFERENCE_OUTSIDE_BAND'}")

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

def snapshots_fresh(baseline: Snapshot, fresh: Snapshot, controlled_indices: Sequence[int],
                    gates: GateResult) -> FreshDriftAssessment:
    """Apply role-aware pre-confirmation versus Fresh drift policy."""
    names_same = baseline.names == fresh.names == list(EXPECTED_NAMES)
    gates.add("fresh recheck exact joint order", names_same, "exact" if names_same else "changed")
    if len(baseline.positions) != EXPECTED_COUNT or len(fresh.positions) != EXPECTED_COUNT:
        gates.add("fresh target joint strict drift", False, "invalid vector length")
        gates.add("fresh non-target hard-stop drift", False, "invalid vector length")
        return FreshDriftAssessment(float("inf"), None, float("inf"), None)
    drifts = [abs(float(a) - float(b)) for a, b in zip(baseline.positions, fresh.positions)]
    controlled = tuple(int(i) for i in controlled_indices)
    target_index, target_max = _maximum_indexed([(i, drifts[i]) for i in controlled])
    non_target_index, non_target_max = _maximum_indexed(
        [(i, drifts[i]) for i in range(EXPECTED_COUNT) if i not in controlled]
    )
    target_detail = (
        f"max_drift={target_max:.12f} rad at [{target_index}] "
        f"{EXPECTED_NAMES[target_index] if target_index is not None else 'none'}; "
        f"strict_tolerance={TARGET_FRESHNESS_TOLERANCE_RAD:.12f} rad; "
        f"controlled={[(i, drifts[i]) for i in controlled]!r}"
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
    soft_contains = ("maximum command step",)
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
        full = f"{'PASS' if item.passed else 'FAIL':4} | {item.name} | {item.detail}"
        compact_detail = item.detail
        if "twist_types=" in compact_detail:
            compact_detail = compact_detail.split(", twist_types=", 1)[0]
        reporter.emit_console(full, f"{'PASS' if item.passed else 'FAIL':4} | {item.name} | {compact_detail}")
    for warning in gates.warnings: reporter.emit(f"WARN | {warning}")
    reporter.emit(f"gate verdict : {'PASS' if gates.passed else 'FAIL'}")

def emit_snapshot(snapshot: Snapshot, target: Sequence[float], action: Action,
                  reporter: Reporter, title: str) -> None:
    reporter.section(title); reporter.emit(f"action     : {action.action_id} | {action.label}")
    reporter.emit(f"controlled : {snapshot.controlled}"); reporter.emit(f"type       : {snapshot.end_type!r}")
    actual_transition_indices = transition_indices(snapshot.positions, target)
    reporter.emit(f"anchor mode: {'RETURN captured level-3 reference' if action.is_restore else 'fixed startup-reference absolute pose'}")
    reporter.emit(f"pose offsets: {list(action.offsets_rad)!r}")
    reporter.emit(f"pose indices: {action.controlled_indices!r}")
    reporter.emit(f"live transition indices: {actual_transition_indices!r}")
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
                             action: Action, controlled_indices: Sequence[int],
                             min_seconds: float, max_seconds: float,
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
            jumps = [abs(snapshot.positions[i] - previous_valid[i]) for i in range(EXPECTED_COUNT)]
            # A commanded joint may legitimately traverse its entire requested
            # component between two 50 ms samples.  Keep the fixed outlier
            # allowance, but add only that joint's known live-to-target command.
            # Uncommanded joints retain the strict fixed threshold.
            jump_limits = [MAX_SAMPLE_JUMP_RAD + abs(float(target[i]) - float(initial_positions[i]))
                           for i in range(EXPECTED_COUNT)]
            jump_failures = [(i, jumps[i], jump_limits[i]) for i in range(EXPECTED_COUNT)
                             if jumps[i] > jump_limits[i]]
            if jump_failures:
                essential.append(f"sample jump outside command-aware limits {jump_failures!r}")
            valid = not essential; note = "" if valid else "failed: " + ", ".join(essential)
            sample = ResponseSample(elapsed, list(snapshot.positions), list(snapshot.velocities), errors, valid, note)
            samples.append(sample)
            if valid: previous_valid = list(snapshot.positions)
            controlled = tuple(int(i) for i in controlled_indices)
            controlled_error = max((abs(errors[i]) for i in controlled), default=0.0)
            non_target_drift = max((abs(snapshot.positions[i] - float(initial_positions[i]))
                                    for i in range(EXPECTED_COUNT) if i not in controlled), default=0.0)
            controlled_text = ", ".join(f"{i}:{snapshot.positions[i]:.9f}/{errors[i]:+.9f}" for i in controlled)
            reporter.emit(f"sample {number:03d}: t={elapsed:.4f}s, controlled(pos/error)=[{controlled_text}], "
                          f"max_controlled_error={controlled_error:.6f}, max_other_drift={non_target_drift:.6f}, "
                          f"valid={'YES' if valid else 'NO'}{'; '+note if note else ''}")
        except Exception as exc:
            note = short_exception(exc); samples.append(ResponseSample(elapsed, [], [], [], False, note))
            reporter.emit(f"sample {number:03d}: t={elapsed:.4f}s, read error ({note})")
        valid_samples = [s for s in samples if s.valid and len(s.positions) == EXPECTED_COUNT]
        collection_elapsed = time.monotonic() - collection_start
        if collection_elapsed >= min_seconds and settled_now(valid_samples, target, controlled_indices):
            reporter.emit("adaptive sampling stop: minimum window complete and all controlled joints settled")
            break
        remaining = sample_interval - (time.monotonic() - started)
        if remaining > 0: time.sleep(remaining)
    return samples

def calculate_action_metrics(action: Action, controlled_indices: Sequence[int],
                             samples: Sequence[ResponseSample], initial: Sequence[float],
                             target: Sequence[float]) -> ActionMetrics:
    valid = [s for s in samples if s.valid and len(s.positions) == EXPECTED_COUNT and len(s.velocities) == EXPECTED_COUNT]
    invalid_count = len(samples) - len(valid); invalid_ratio = invalid_count / len(samples) if samples else 1.0
    if len(valid) < MIN_RESPONSE_SAMPLES:
        raise RuntimeError(f"insufficient valid samples: {len(valid)}; required>={MIN_RESPONSE_SAMPLES}")
    joints: List[JointMetric] = []
    metric_indices = tuple(index for index in controlled_indices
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
                     for i in range(EXPECTED_COUNT) if i not in metric_indices), default=0.0)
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
    return ActionMetrics(action.action_id, action.label, metric_indices, len(samples), len(valid),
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
        reporter.emit(f"  max abs velocity        : {j.max_abs_velocity:.9f} rad/s")


def emit_ancillary_monitor(samples: Sequence[ResponseSample], initial: Sequence[float],
                           target: Sequence[float], reporter: Reporter) -> None:
    """Report the three finger-ABAD axes without using them to qualify the intended pose."""
    reporter.section("FINGER-ABAD ANCILLARY MONITOR (NOT PART OF INTENDED-JOINT QUALIFICATION)")
    valid = [sample for sample in samples
             if sample.valid and len(sample.positions) == EXPECTED_COUNT]
    if not valid or len(initial) != EXPECTED_COUNT or len(target) != EXPECTED_COUNT:
        reporter.emit("status                : unavailable (no valid complete sample)")
        return
    final = valid[-1].positions
    rows = []
    for index in ANCILLARY_INDICES:
        peak_drift = max(abs(sample.positions[index] - float(initial[index])) for sample in valid)
        final_drift = float(final[index]) - float(initial[index])
        final_target_error = abs(float(final[index]) - float(target[index]))
        rows.append((index, peak_drift, final_drift, final_target_error))
        reporter.emit(
            f"[{index}] {EXPECTED_NAMES[index]} | peak_initial_drift={peak_drift:.12f} rad | "
            f"final_initial_drift={final_drift:+.12f} rad | final_target_error={final_target_error:.12f} rad"
        )
    peak_row = max(rows, key=lambda row: row[1])
    residual_row = max(rows, key=lambda row: row[3])
    state = "MONITOR" if peak_row[1] > NON_TARGET_MONITOR_THRESHOLD_RAD else "STABLE"
    reporter.emit(f"ancillary status      : {state}; never included in pregrasp completion")
    reporter.emit(f"maximum peak drift    : {peak_row[1]:.12f} rad at [{peak_row[0]}] {EXPECTED_NAMES[peak_row[0]]}")
    reporter.emit(f"maximum target error  : {residual_row[3]:.12f} rad at [{residual_row[0]}] {EXPECTED_NAMES[residual_row[0]]}")


def emit_visible_motion_result(action: Action, metrics: ActionMetrics,
                               post_health_ok: bool, reporter: Reporter) -> None:
    """Print a compact operator-facing seven-joint pregrasp result."""
    reporter.section("TRAY-PREGRASP / BACKOFF RESULT")
    if action.is_restore:
        reporter.emit("Command action      : RETURN STARTUP 119 LEVEL-3 REFERENCE")
    else:
        reporter.emit(f"Command action      : {action.direction} LEVEL {action.level}")
        reporter.emit("Reference offsets   : " + repr([
            (i, action.offsets_rad[i]) for i in PREGRASP_INDICES
        ]))
    reporter.emit(f"Raw classification  : {metrics.result}")
    by_index = {joint.joint_index: joint for joint in metrics.joints}
    for index in PREGRASP_INDICES:
        joint = by_index.get(index)
        short_name = EXPECTED_NAMES[index].split("_hand_l_", 1)[-1].replace("_joint", "")
        if joint is None:
            reporter.emit(f"idx{EXPECTED_NAMES[index][3:5]} {short_name:<14}: unavailable")
        else:
            reporter.emit(
                f"idx{EXPECTED_NAMES[index][3:5]} {short_name:<14}: "
                f"{math.degrees(joint.observed_delta):+.2f} deg "
                f"({100.0 * joint.completion_fraction:.1f}%)"
            )
    thumb_min = min((100.0 * by_index[i].completion_fraction for i in THUMB_INDICES if i in by_index),
                    default=float("nan"))
    pip_min = min((100.0 * by_index[i].completion_fraction for i in PIP_INDICES if i in by_index),
                  default=float("nan"))
    reporter.emit(f"Thumb min completion: {thumb_min:.1f}%")
    reporter.emit(f"PIP min completion  : {pip_min:.1f}%")
    qualification_indices = (
        tuple(live_index for live_index in metrics.controlled_indices)
        if action.is_restore
        else QUALIFICATION_INDICES_BY_KEY.get(action.key, tuple())
    )
    reporter.emit(f"Step qualification joints: {qualification_indices!r}")
    if action.is_restore:
        reporter.emit("Next-level qualified: N/A (restore action)")
    else:
        reporter.emit(f"Next-step qualified : {'YES' if action_metrics_qualify(action, metrics) else 'NO'}")
    reporter.emit(f"Robot health/error  : {'NONE' if post_health_ok else 'POST-COMMAND GATE FAILED'}")
    reporter.emit(f"Collision           : {'NONE' if post_health_ok else 'CHECK DETAILED REPORT'}")
    reporter.emit("TARGET IS HELD: visually inspect thumb-inside / four-fingers-outside clearance before selecting another action.")


def action_metrics_qualify(action: Action, metrics: Optional[ActionMetrics]) -> bool:
    """Qualify each trial's new axis set; every backoff qualifies all seven."""
    if metrics is None or metrics.invalid_ratio > MAX_INVALID_SAMPLE_RATIO:
        return False
    required = QUALIFICATION_INDICES_BY_KEY.get(action.key, tuple())
    by_index = {joint.joint_index: joint for joint in metrics.joints}
    if not required or any(index not in by_index for index in required):
        return False
    thresholds = {0: MIN_COMPLETION_FRACTION, 1: MIN_COMPLETION_FRACTION, 2: 0.50,
                  4: MIN_LEVEL_ADVANCE_COMPLETION_FRACTION,
                  5: MIN_LEVEL_ADVANCE_COMPLETION_FRACTION,
                  7: MIN_LEVEL_ADVANCE_COMPLETION_FRACTION,
                  9: MIN_LEVEL_ADVANCE_COMPLETION_FRACTION}
    return all(by_index[index].peak_progress_fraction >= ONSET_FRACTION
               and by_index[index].completion_fraction >= thresholds[index]
               for index in required)


def confirmation_matches(response: str, action: Action) -> bool:
    return response == action.token


def request_confirmation(action: Action, controlled_indices: Sequence[int],
                         live: Sequence[float], target: Sequence[float],
                         reporter: Reporter) -> bool:
    reporter.section(f"[CONFIRM ACTION {action.action_id}]")
    controlled = tuple(int(i) for i in controlled_indices)
    reporter.emit(f"REAL ACTION: {action.label}; live transition indices={controlled}")
    reporter.emit(f"Startup-reference offsets: {list(action.offsets_rad)!r}")
    reporter.emit("Live-to-target components: " + repr([
        float(target[i]) - float(live[i]) for i in range(EXPECTED_COUNT)
    ]))
    reporter.emit("Exactly one move_ee_pos payload will be sent. There is no automatic return.")
    reporter.emit("Keep the hand and tray out of contact; keep the workspace clear and emergency stop available.")
    reporter.emit(f"Type exactly {action.token} (uppercase, no spaces). Any difference cancels:")
    try: response = input("confirmation> ")
    except (EOFError, KeyboardInterrupt):
        reporter.emit("Confirmation cancelled. No command sent."); return False
    accepted = confirmation_matches(response, action)
    reporter.emit("Exact pose token accepted." if accepted else "Confirmation mismatch. No command sent.")
    return accepted

def countdown(seconds: int, reporter: Reporter) -> None:
    reporter.section("[FINAL COUNTDOWN - CTRL+C TO ABORT]")
    for remaining in range(seconds, 0, -1):
        reporter.emit(f"transmission in {remaining} ..."); time.sleep(1.0)
    reporter.section(">>> WATCH THE THUMB, FOUR FINGERTIPS, AND TRAY CLEARANCE NOW - MOTION STARTS IMMEDIATELY <<<")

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
              "fresh_non_target_max_joint_name", "gate_disposition", "result", "detail"]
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
                           fresh_other_name, record.gate_disposition]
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
              "offsets_rad", "transmitted", "result", "detail"]
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.writer(handle); writer.writerow(header)
        for action in ACTIONS:
            record = latest.get(action.key)
            writer.writerow([action.key, action.action_id, action.label, int(action.is_restore),
                             repr(action.controlled_indices), repr(action.offsets_rad),
                             int(bool(record and record.transmitted)),
                             record.result if record else "", record.detail if record else ""])


def emit_pose_summary(reporter: Reporter, records: Sequence[ActionRecord]) -> None:
    latest = {record.action.key: record for record in records}
    reporter.section("[120 v1 TRAY-PREGRASP SUMMARY]")
    reporter.emit("key | action                         | state/result")
    reporter.emit("-" * 112)
    for action in ACTIONS:
        record = latest.get(action.key)
        state = "AVAILABLE" if record is None else f"{record.result}; transmitted={record.transmitted}"
        reporter.emit(f"{action.key:>3} | {action.action_id:<30} | {state}")


def emit_menu(reporter: Reporter, captured: Snapshot, executed: Set[str], latched: bool,
              branch_active: Optional[str], completed_level: int,
              pose_active: Optional[str]) -> None:
    reporter.section("[120 v1 TRAY-PREGRASP MENU]")
    reporter.emit("[R] Current state / health check (no command)")
    reporter.emit("TRAY TRIALS AROUND CAPTURED 119 LEVEL-3 REFERENCE")
    for action in ACTIONS:
        if action.key == "5":
            reporter.emit("RETURN TO VERIFIED REFERENCE")
        elif action.key == "6":
            reporter.emit("SAFE ONE-WAY BACKOFF")
        available, detail = ladder_availability(
            action, captured.positions, branch_active, completed_level, executed
        )
        state = "AVAILABLE" if available and not latched else "BLOCKED"
        if latched:
            detail = "session command latch is HARD_BLOCKED"
        reporter.emit(f"[{action.key}] {action.label:<94} | {state}: {detail}")
    reporter.emit("[S] Show live pose summary (no command)")
    reporter.emit("[0] Finish session and write outputs")
    reporter.emit(f"last selected pose : {pose_active or 'STARTUP 119 LEVEL-3 REFERENCE'}")
    reporter.emit(f"active ladder : {branch_active or 'NONE'}; qualified level={completed_level}")
    reporter.emit(f"transition policy  : absolute reference targets; live step <= {MAX_LEVEL_STEP_COMPONENT_RAD:.3f} rad")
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
                state=self.state["left_end_state"]["end_states"][index]
                before=float(state["position"]); after=before+self.response_gain*(target-before)
                if abs(target-after)<1e-7: after=target
                state["position"]=after; state["velocity"]=(after-before)/0.01
        return copy.deepcopy(self.state)
    def get_motion_control_status(self) -> FakeMotionStatus: return copy.deepcopy(self.motion_status)
    def move_ee_pos(self, payload: Any) -> int:
        self.transmit_count += 1; self.command_target=payload_positions(payload); return 0


def nominal_fake_state() -> Dict[str, Any]:
    positions=list(REFERENCE_119_LEVEL3_LIVE)
    states=[{"id":i,"enable":True,"position":p,"velocity":0.0,"effort":0.0,"err_code":0}
            for i,p in enumerate(positions)]
    return {"left_end_state":{"controlled":True,"type":1,"names":list(EXPECTED_NAMES),"end_states":states},
            "right_end_state":{"controlled":True,"type":1,"names":[],"end_states":[]}}


def snapshot_from_state(state: Mapping[str, Any], prefix: str="test") -> Tuple[Snapshot, GateResult]:
    gates=GateResult(); snapshot=extract_snapshot(state,gates,prefix)
    if snapshot is None: raise RuntimeError("fixture snapshot unavailable")
    return snapshot,gates


def validate_fake_state(state: Mapping[str, Any], action: Action) -> bool:
    captured,gates=snapshot_from_state(state)
    target=build_target_positions(captured.positions,action)
    validate_target(captured.positions,target,action,gates,"test")
    validate_live_start(captured,captured,target,action,gates,"test")
    return gates.passed


def simulate_action(action: Action, reporter: Reporter, response_gain: float=0.75) -> Tuple[bool, ActionRecord]:
    state=nominal_fake_state(); captured,_=snapshot_from_state(state,"captured")
    robot=FakeRobot(state); robot.response_gain=response_gain; gates=GateResult()
    value,_=get_end_state_with_retry(robot,3,0.0); live=extract_snapshot(value,gates,"self-test")
    validate_motion_status(robot,gates,"self-test")
    if live is None: raise RuntimeError("fake live snapshot unavailable")
    target=build_target_positions(captured.positions,action)
    live_transition=transition_indices(live.positions,target)
    # Payload transitions and pose qualification are deliberately separate.
    # An absolute ten-joint payload may include tiny ancillary corrections, but
    # thumb/finger pregrasp qualification is based only on the intended seven pregrasp joints.
    metric_indices=PREGRASP_INDICES
    validate_target(captured.positions,target,action,gates,"self-test")
    validate_live_start(captured,live,target,action,gates,"self-test")
    payload=build_payload(FakeGDK,target); validate_payload(payload,target,gates,"self-test")
    if not gates.passed: raise RuntimeError("fake gates failed")
    start=time.monotonic(); result=transmit_once(robot,payload)
    samples=collect_response_samples(robot,live.positions,target,action,metric_indices,0.12,0.25,0.01,reporter,start)
    metrics=calculate_action_metrics(action,metric_indices,samples,live.positions,target)
    record=ActionRecord(sequence=1,action=action,transmitted=True,
                        api_accepted=result_is_success(FakeGDK,result),metrics=metrics,
                        samples=samples,initial_positions=list(live.positions),target_positions=list(target),
                        gate_disposition="PASS",result=metrics.result,detail=metrics.detail)
    expected="PASS" if response_gain>0.0 else "NO_RESPONSE"
    return record.api_accepted and metrics.result==expected and robot.transmit_count==1,record


def run_self_test(reporter: Reporter) -> bool:
    reporter.section("[SELF-TEST: MOCKS ONLY - NO REAL GDK]")
    tests: List[Tuple[str, bool, str]] = []

    trial_ok, trial_record = simulate_action(ACTION_BY_SELECTION["1"], reporter)
    tests.append(("thumb-ABAD trim action", trial_ok, trial_record.detail))
    backoff_ok, backoff_record = simulate_action(ACTION_BY_SELECTION["6"], reporter)
    tests.append(("seven-joint first backoff action", backoff_ok, backoff_record.detail))
    no_ok, no_response = simulate_action(ACTION_BY_SELECTION["1"], reporter, response_gain=0.0)
    tests.append(("clean no-response classification", no_ok, no_response.result))

    trials = tuple(a for a in EXPERIMENTAL_ACTIONS if a.direction == "TRAY_TRIAL")
    backoffs = tuple(a for a in EXPERIMENTAL_ACTIONS if a.direction == "BACKOFF")
    tests.append(("four cumulative tray trials", len(trials) == 4 and [a.level for a in trials] == [1,2,3,4], ""))
    tests.append(("one level-3 reference-return action", RESTORE_ACTION.is_restore and RESTORE_ACTION.key == "5", ""))
    tests.append(("three staged backoff targets", len(backoffs) == 3 and [a.level for a in backoffs] == [1,2,3], ""))
    tests.append(("exact ABAD evidence trim",
                  ACTION_BY_SELECTION["1"].offsets_rad[1] == -THUMB_ABAD_LEVEL3_OVERSHOOT_RAD,
                  f"trim={ACTION_BY_SELECTION['1'].offsets_rad[1]:.12f}"))
    tests.append(("final trial controls exactly seven intended joints",
                  ACTION_BY_SELECTION["4"].controlled_indices == PREGRASP_INDICES,
                  repr(ACTION_BY_SELECTION["4"].controlled_indices)))
    tests.append(("derived baseline is inverse nominal 119 level-3 command",
                  all(ACTION_BY_SELECTION["8"].offsets_rad[i] == value for i, value in
                      {0:0.150,1:-0.150,2:-0.075,4:0.150,5:0.150,7:0.150,9:0.150}.items()), ""))

    tests.append(("Fresh hard stop remains evidence-derived",
                  NON_TARGET_EVIDENCE_MAX_RAD < NON_TARGET_HARD_STOP_RAD <= 0.008,
                  f"evidence={NON_TARGET_EVIDENCE_MAX_RAD:.12f}, hard_stop={NON_TARGET_HARD_STOP_RAD:.12f}"))
    tests.append(("exact token accepted", confirmation_matches(ACTIONS[0].token, ACTIONS[0]), ""))
    tests.append(("wrong token rejected", not confirmation_matches(ACTIONS[1].token, ACTIONS[0]), ""))
    tests.append(("whitespace token rejected", not confirmation_matches(" " + ACTIONS[0].token, ACTIONS[0]), ""))

    captured, _ = snapshot_from_state(nominal_fake_state(), "captured")
    startup_reporter = Reporter()
    tests.append(("recorded 119 held pose passes startup gate",
                  validate_startup_reference(captured, startup_reporter), ""))
    wrong_start = copy.deepcopy(nominal_fake_state())
    wrong_start["left_end_state"]["end_states"][1]["position"] += STARTUP_REFERENCE_TOLERANCE_RAD + 0.001
    wrong_snapshot, _ = snapshot_from_state(wrong_start, "wrong-start")
    tests.append(("startup mismatch hard-blocks motion",
                  not validate_startup_reference(wrong_snapshot, Reporter()), ""))

    target_gate_results = []
    for action in ACTIONS:
        gates = GateResult(); target = build_target_positions(captured.positions, action)
        validate_target(captured.positions, target, action, gates, "test")
        available, _ = target_limit_availability(captured.positions, action)
        target_gate_results.append((action.key, gates.passed, available))
    tests.append(("all eight targets pass official-limit availability",
                  all(gate_ok and available for _, gate_ok, available in target_gate_results),
                  repr(target_gate_results)))

    tests.append(("both trial and backoff ladders can start at held level 3",
                  ladder_availability(ACTION_BY_SELECTION["1"], captured.positions, None, 0, set())[0]
                  and ladder_availability(ACTION_BY_SELECTION["6"], captured.positions, None, 0, set())[0], ""))
    tests.append(("trial 2 unlocks only after trial 1",
                  not ladder_availability(ACTION_BY_SELECTION["2"], captured.positions, None, 0, set())[0]
                  and ladder_availability(ACTION_BY_SELECTION["2"], captured.positions,
                                           "TRAY_TRIAL", 1, {"1"})[0], ""))
    tests.append(("return to level 3 blocked after backoff starts",
                  not ladder_availability(RESTORE_ACTION, captured.positions,
                                           "BACKOFF", 1, {"6"})[0], ""))

    trial_targets = [build_target_positions(captured.positions, a) for a in trials]
    trial_steps = [max(abs(trial_targets[i][j] - (captured.positions[j] if i == 0 else trial_targets[i-1][j]))
                       for j in range(EXPECTED_COUNT)) for i in range(len(trial_targets))]
    backoff_targets = [build_target_positions(captured.positions, a) for a in backoffs]
    backoff_steps = [max(abs(backoff_targets[i][j] - (captured.positions[j] if i == 0 else backoff_targets[i-1][j]))
                         for j in range(EXPECTED_COUNT)) for i in range(len(backoff_targets))]
    tests.append(("ideal trial increments <= 0.010 rad",
                  max(trial_steps) <= 0.010000000001, repr(trial_steps)))
    tests.append(("ideal backoff increments are 0.050 rad",
                  all(math.isclose(v, 0.05, abs_tol=1e-12) for v in backoff_steps), repr(backoff_steps)))

    wrong = nominal_fake_state()
    wrong["left_end_state"]["names"][4], wrong["left_end_state"]["names"][5] = (
        wrong["left_end_state"]["names"][5], wrong["left_end_state"]["names"][4])
    _, wrong_g = snapshot_from_state(wrong)
    tests.append(("wrong joint order rejected", not wrong_g.passed, ""))
    moving = nominal_fake_state(); moving["left_end_state"]["end_states"][4]["velocity"] = 0.2
    _, moving_g = snapshot_from_state(moving)
    tests.append(("moving hand rejected", not moving_g.passed, ""))
    unhealthy = nominal_fake_state(); unhealthy["left_end_state"]["end_states"][4]["err_code"] = 7
    _, unhealthy_g = snapshot_from_state(unhealthy)
    tests.append(("joint error rejected", not unhealthy_g.passed, ""))

    near = list(captured.positions); near[1] += BASELINE_ACCEPTANCE_EVIDENCE_MAX_RAD
    outside = list(captured.positions); outside[1] += BASELINE_ACCEPTANCE_BAND_RAD + 0.000001
    tests.append(("measured residual accepted near reference", assess_baseline(captured.positions, near).accepted, ""))
    tests.append(("residual above reference band rejected", not assess_baseline(captured.positions, outside).accepted, ""))
    tests.append(("trial metrics contain only the moved joint",
                  trial_record.metrics is not None
                  and trial_record.metrics.controlled_indices == (1,)
                  and tuple(j.joint_index for j in trial_record.metrics.joints) == (1,),
                  repr(trial_record.metrics.controlled_indices if trial_record.metrics else None)))
    tests.append(("trial qualifies on moved joint", action_metrics_qualify(ACTION_BY_SELECTION["1"], trial_record.metrics), ""))
    tests.append(("backoff metrics contain all seven intended joints",
                  backoff_record.metrics is not None
                  and backoff_record.metrics.controlled_indices == PREGRASP_INDICES, ""))

    contaminated = list(trial_record.samples)
    contaminated.insert(3, ResponseSample(0.025, [999.0]*EXPECTED_COUNT, [0.0]*EXPECTED_COUNT,
                                          [999.0]*EXPECTED_COUNT, False, "simulated invalid outlier"))
    filtered = calculate_action_metrics(ACTION_BY_SELECTION["1"], PREGRASP_INDICES,
                                        contaminated, trial_record.initial_positions,
                                        trial_record.target_positions)
    tests.append(("invalid outlier retained but excluded",
                  filtered.invalid_samples == 1 and filtered.result == "PASS",
                  f"invalid={filtered.invalid_samples}"))

    no_cm = FakeRobot(nominal_fake_state()); delattr(no_cm.motion_status, "control_mode")
    g = GateResult(); validate_motion_status(no_cm, g, "test")
    tests.append(("missing control_mode rejected", not g.passed, ""))
    planning = FakeRobot(nominal_fake_state(), mode=2); g = GateResult(); validate_motion_status(planning, g, "test")
    tests.append(("planning mode rejected", not g.passed, ""))
    collision = FakeRobot(nominal_fake_state()); collision.motion_status.collision_pairs_1 = ["a/b"]
    g = GateResult(); validate_motion_status(collision, g, "test")
    tests.append(("collision rejected", not g.passed, ""))

    with tempfile.TemporaryDirectory() as td:
        trace = Path(td)/"trace.csv"; summary = Path(td)/"summary.csv"; poses = Path(td)/"poses.csv"
        write_trace_csv(trace, [trial_record, backoff_record, no_response])
        write_summary_csv(summary, [trial_record, backoff_record, no_response])
        write_pose_csv(poses, [trial_record, backoff_record, no_response])
        trace_cols = len(next(csv.reader(trace.open(encoding="utf-8"))))
        summary_cols = len(next(csv.reader(summary.open(encoding="utf-8"))))
        pose_rows = list(csv.reader(poses.open(encoding="utf-8")))
        tests.append(("trace CSV schema", trace_cols == 47, f"columns={trace_cols}"))
        tests.append(("summary CSV schema", summary_cols == 20, f"columns={summary_cols}"))
        tests.append(("pose CSV schema and eight-action coverage",
                      len(pose_rows) == 9 and len(pose_rows[0]) == 9,
                      f"rows={len(pose_rows)}"))

    reporter.section("[SELF-TEST MATRIX]")
    for name, passed, detail in tests:
        reporter.emit(f"{'PASS' if passed else 'FAIL':4} | {name} | {detail}")
    overall = all(passed for _, passed, _ in tests)
    reporter.emit(f"self-test overall : {'PASS' if overall else 'FAIL'}")
    reporter.emit("real GDK imported : NO")
    reporter.emit("real robot commanded : NO")
    return overall


def parse_args(argv: Optional[Sequence[str]]=None) -> argparse.Namespace:
    parser=argparse.ArgumentParser(description="Interactive LEFT O10 tray-pregrasp pose characterization and staged backoff; PyCharm Run needs no arguments.")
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
    live_transition=transition_indices(live.positions,target)
    metric_indices=PREGRASP_INDICES
    validate_target(captured.positions,target,action,gates,"candidate")
    validate_live_start(captured,live,target,action,gates,"candidate")
    payload=build_payload(gdk,target); validate_payload(payload,target,gates,"candidate")
    emit_snapshot(live,target,action,reporter,"[LIVE + FIXED CANDIDATE TARGET]")
    emit_checks(gates,reporter,"[PRE-EXECUTION GATES]")
    if not gates.passed:
        record.gate_disposition=gate_disposition(gates); record.result=record.gate_disposition
        record.detail=f"pre-execution gates failed ({record.gate_disposition})"
        return record,record.gate_disposition=="HARD_BLOCK",command_count
    max_command=max(abs(target[i]-live.positions[i]) for i in range(EXPECTED_COUNT))
    record.initial_positions=list(live.positions); record.target_positions=list(target)
    if action.is_restore:
        baseline_assessment=assess_baseline(captured.positions,live.positions)
        emit_baseline_assessment(baseline_assessment,reporter,"[REFERENCE RETURN PRE-CHECK - ALL JOINT MONITOR]")
        pregrasp_assessment=assess_baseline_subset(captured.positions,live.positions,PREGRASP_INDICES)
        emit_pregrasp_baseline_assessment(
            pregrasp_assessment,reporter,"[REFERENCE RETURN PRE-CHECK - SEVEN-JOINT QUALIFICATION]"
        )
        if pregrasp_assessment.accepted:
            record.gate_disposition="PASS"; record.result="LEVEL3_REFERENCE_RESTORED"
            record.detail=("reference return not transmitted; all seven intended-joint residuals are inside the "
                           f"{BASELINE_ACCEPTANCE_BAND_RAD:.6f} rad band; ancillary residuals monitored only")
            reporter.emit(record.detail); return record,False,command_count
    elif max_command <= POSE_NOOP_TOLERANCE_RAD:
        record.gate_disposition="PASS"; record.result="ALREADY_AT_TARGET"
        record.detail=f"pose not transmitted; max command {max_command:.12f} rad <= no-op tolerance"
        reporter.emit(record.detail); return record,False,command_count
    if not live_transition:
        record.result="SAFE_CANCEL"; record.detail="no non-zero live transition component"
        reporter.emit(record.detail); return record,False,command_count
    if not request_confirmation(action,live_transition,live.positions,target,reporter):
        record.result="SAFE_CANCEL"; record.detail="exact pose token not accepted"; return record,False,command_count
    countdown(args.countdown,reporter)
    fresh_gates=GateResult(); fresh_value,_=get_end_state_with_retry(robot,args.retries,args.retry_interval,reporter,"fresh")
    fresh=extract_snapshot(fresh_value,fresh_gates,"fresh"); validate_motion_status(robot,fresh_gates,"fresh")
    if fresh is None: raise RuntimeError("fresh snapshot unavailable")
    fresh_gate_indices=live_transition if action.is_restore else action.controlled_indices
    fresh_drift=snapshots_fresh(live,fresh,fresh_gate_indices,fresh_gates)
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
    fresh_controlled=transition_indices(fresh.positions,target)
    fresh_max_command=max(abs(target[i]-fresh.positions[i]) for i in range(EXPECTED_COUNT))
    if action.is_restore:
        fresh_baseline=assess_baseline(captured.positions,fresh.positions)
        emit_baseline_assessment(fresh_baseline,reporter,"[REFERENCE RETURN FRESH PRE-CHECK - ALL JOINT MONITOR]")
        fresh_pregrasp=assess_baseline_subset(captured.positions,fresh.positions,PREGRASP_INDICES)
        emit_pregrasp_baseline_assessment(
            fresh_pregrasp,reporter,"[REFERENCE RETURN FRESH PRE-CHECK - SEVEN-JOINT QUALIFICATION]"
        )
        if fresh_pregrasp.accepted:
            record.gate_disposition="PASS"; record.result="LEVEL3_REFERENCE_RESTORED"
            record.initial_positions=list(fresh.positions); record.target_positions=list(target)
            record.detail="reference return cancelled before transmission because all seven intended joints are already in band"
            reporter.emit(record.detail); return record,False,command_count
    elif fresh_max_command <= POSE_NOOP_TOLERANCE_RAD:
        record.gate_disposition="PASS"; record.result="ALREADY_AT_TARGET"
        record.initial_positions=list(fresh.positions); record.target_positions=list(target)
        record.detail="pose cancelled before transmission because Fresh State is already at target"
        reporter.emit(record.detail); return record,False,command_count
    if not fresh_controlled:
        record.result="SAFE_CANCEL"; record.detail="Fresh State has no non-zero transition component"
        reporter.emit(record.detail); return record,False,command_count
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
    record.samples=collect_response_samples(robot,fresh.positions,target,action,metric_indices,args.min_sample_seconds,
                                            args.max_sample_seconds,args.sample_interval,reporter,command_start)
    try:
        record.metrics=calculate_action_metrics(action,metric_indices,record.samples,fresh.positions,target)
        record.result=record.metrics.result; record.detail=record.metrics.detail; emit_action_metrics(record.metrics,reporter)
        emit_ancillary_monitor(record.samples,fresh.positions,target,reporter)
        if action.is_restore and record.metrics.result != "DATA_FAIL":
            valid_samples=[sample for sample in record.samples
                           if sample.valid and len(sample.positions)==EXPECTED_COUNT]
            if valid_samples:
                restored=assess_baseline(captured.positions,valid_samples[-1].positions)
                emit_baseline_assessment(restored,reporter,"[REFERENCE RETURN POST-COMMAND - ALL JOINT MONITOR]")
                restored_pregrasp=assess_baseline_subset(
                    captured.positions,valid_samples[-1].positions,PREGRASP_INDICES
                )
                emit_pregrasp_baseline_assessment(
                    restored_pregrasp,reporter,
                    "[REFERENCE RETURN POST-COMMAND - SEVEN-JOINT QUALIFICATION]"
                )
                if restored_pregrasp.accepted:
                    original_result=record.result
                    record.result="LEVEL3_REFERENCE_RESTORED"
                    record.detail=(f"all seven final intended-joint residuals <= {BASELINE_ACCEPTANCE_BAND_RAD:.6f} rad; "
                                   f"raw pregrasp response classification={original_result}; ancillary residuals monitored only")
    except Exception as exc:
        record.result="DATA_FAIL"; record.detail=short_exception(exc); reporter.emit(f"metrics failed: {record.detail}")
    post=GateResult(); validate_motion_status(robot,post,"post-command"); emit_checks(post,reporter,"[POST-COMMAND STATUS]")
    if not post.passed:
        record.result="HEALTH_FAIL"; record.detail=(record.detail+"; " if record.detail else "")+"post-command status failed"
    if record.metrics is not None:
        emit_visible_motion_result(action,record.metrics,post.passed,reporter)
    latched=record.result in HARD_RESULT_STATES
    if record.result in ("NO_RESPONSE", "PARTIAL_RESPONSE"):
        reporter.emit("Characterization result retained; another absolute pose remains available if its live-step gate passes.")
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
        emit_baseline_assessment(
            assess_baseline(captured.positions,snapshot.positions),
            reporter,
            "[READ-ONLY BASELINE ACCEPTANCE]",
        )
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
    disposition=gate_disposition(gates); reporter.emit(f"startup reference capture disposition: {disposition}")
    return (snapshot if gates.passed else None), disposition

def emit_session_summary(records: Sequence[ActionRecord],command_count: int,latched: bool,
                         initialized: bool,released: bool,pose_active: Optional[str],
                         reporter: Reporter) -> None:
    reporter.section("120 SESSION SUMMARY")
    reporter.emit(f"commands transmitted : {command_count}/{MAX_COMMANDS_PER_PROCESS}")
    reporter.emit("automatic commands/return : NONE")
    reporter.emit(f"last selected pose at finish : {pose_active or 'NONE / baseline accepted'}")
    reporter.emit(f"command latch final : {'HARD_BLOCKED' if latched else 'READY'}")
    reporter.emit(f"GDK initialized/released : {'PASS' if initialized else 'FAIL'} / {'PASS' if released else 'FAIL'}")
    reporter.emit("seq | action | transmitted | API | result | detail")
    for r in records:
        reporter.emit(f"{r.sequence:>3} | {r.action.action_id:<30} | {str(r.transmitted):<11} | "
                      f"{str(r.api_accepted):<5} | {r.result:<16} | {r.detail}")
    if not records: reporter.emit("No pose action selected.")
    emit_pose_summary(reporter,records)

def main(argv: Optional[Sequence[str]]=None) -> int:
    args=parse_args(argv); reporter=Reporter(); script=Path(__file__).resolve()
    reporter.section(PROGRAM_NAME); reporter.emit(f"script      : {script}")
    reporter.emit(f"timestamp   : {datetime.now().isoformat(timespec='seconds')}")
    reporter.emit(f"mode        : {'SELF-TEST' if args.self_test else 'INTERACTIVE'}")
    reporter.emit("scope       : small tray-pregrasp trials around held 119 level 3 + one-way staged backoff")
    reporter.emit("operator    : inspect thumb-inside / four-fingers-outside clearance after every command; no tray contact")
    reporter.emit(f"startup gate: each live joint within {STARTUP_REFERENCE_TOLERANCE_RAD:.6f} rad of recorded 119 held pose")
    reporter.emit(f"reference band: seven intended joints<={BASELINE_ACCEPTANCE_BAND_RAD:.6f} rad; ancillary joints monitored")
    reporter.emit(f"command caps: trial/backoff live step<={MAX_LEVEL_STEP_COMPONENT_RAD:.6f} rad; reference return<={MAX_RESTORE_COMMAND_COMPONENT_RAD:.6f} rad")
    reporter.emit(f"sampling    : adaptive {args.min_sample_seconds:.2f}-{args.max_sample_seconds:.2f}s @ {args.sample_interval:.3f}s")
    reporter.emit(f"SDK truth   : {SDK_DOCUMENT_NAME} | SHA256 {SDK_DOCUMENT_SHA256}")
    reporter.section("[SOURCE CONTROL-PATH AUDIT]"); audit_ok,errors,digest=audit_source(script)
    reporter.emit(f"status : {'PASS' if audit_ok else 'FAIL'}"); reporter.emit(f"source SHA256 : {digest}")
    for error in errors: reporter.emit(" - "+error)
    if audit_ok:
        reporter.emit("One explicit robot.move_ee_pos(payload) call site; no other control API calls.")
        reporter.emit("Runtime: one non-retried call per confirmation; eight-command total budget.")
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
    branch_active: Optional[str]=None; completed_level=0
    try:
        gdk=import_gdk_or_restart(args,reporter); reporter.section("[LIVE GDK SESSION]")
        init_result=gdk.gdk_init(); initialized=result_is_success(gdk,init_result)
        reporter.emit(f"GDK initialized : {'PASS' if initialized else 'FAIL'} ({init_result!r})")
        if not initialized: raise RuntimeError(f"gdk_init returned {init_result!r}")
        robot=gdk.Robot(); reporter.emit(f"Robot created : PASS ({type_name(robot)})")
        captured, capture_disposition=capture_session_baseline(robot,args,reporter)
        if captured is None: raise RuntimeError(f"immutable startup reference capture failed ({capture_disposition})")
        if not validate_startup_reference(captured, reporter):
            latched=True
            reporter.emit("Startup reference mismatch: command latch HARD_BLOCKED; read-only inspection remains available.")
        while True:
            emit_menu(reporter,captured,executed,latched,branch_active,completed_level,pose_active); choice=read_menu_choice()
            if choice is None or choice=="0": reporter.emit("Session finish selected."); break
            if choice in ("R","r"):
                disposition=perform_read_only_capture(robot,captured,args,reporter)
                if disposition=="HARD_BLOCK": latched=True; reporter.emit("Read-only hard failure; later commands blocked.")
                continue
            if choice in ("S","s"):
                emit_pose_summary(reporter,records); continue
            action=ACTION_BY_SELECTION.get(choice)
            if action is None: reporter.emit("Invalid menu choice; no command sent."); continue
            if latched: reporter.emit("Command latch is HARD_BLOCKED; no later action can execute in this process."); continue
            if command_count>=MAX_COMMANDS_PER_PROCESS: reporter.emit("Command budget exhausted; no command sent."); latched=True; continue
            available, availability_detail=ladder_availability(
                action,captured.positions,branch_active,completed_level,executed
            )
            if not available:
                reporter.emit(f"Level BLOCKED: {availability_detail}. No command sent."); continue
            try:
                record,action_latched,command_count=execute_action(robot,gdk,action,captured,len(records)+1,args,reporter,command_count)
                records.append(record); latched=latched or action_latched
                if action.is_restore:
                    if record.result in ("ACCEPTED_NEAR_BASELINE", "LEVEL3_REFERENCE_RESTORED"):
                        pose_active=None; branch_active=None; completed_level=0
                    elif record.transmitted:
                        pose_active="RESTORE_OUTSIDE_ACCEPTANCE_BAND"
                elif record.transmitted or record.result=="ALREADY_AT_TARGET":
                    if record.transmitted: executed.add(action.key)
                    pose_active=action.action_id; branch_active=action.direction
                    qualified=(record.result=="ALREADY_AT_TARGET" or (
                        action_metrics_qualify(action, record.metrics)
                        and record.result not in HARD_RESULT_STATES
                    ))
                    if qualified:
                        completed_level=max(completed_level,action.level)
                        ladder = sorted((candidate for candidate in EXPERIMENTAL_ACTIONS
                                         if candidate.direction == action.direction),
                                        key=lambda candidate: candidate.level)
                        next_action = next((candidate for candidate in ladder
                                            if candidate.level == completed_level + 1), None)
                        if next_action is not None:
                            next_limit_ok, next_limit_detail = target_limit_availability(captured.positions,next_action)
                            reporter.emit(
                                f"NEXT STEP {'AVAILABLE' if next_limit_ok else 'BLOCKED'} after physical inspection: "
                                f"{next_action.action_id}; {next_limit_detail}"
                            )
                        elif action.direction == "TRAY_TRIAL":
                            reporter.emit("Tray trial ladder complete. Return to the 119 level-3 reference, then back off.")
                        else:
                            reporter.emit("Safe backoff complete: derived baseline is held. Finish the session; no automatic motion follows.")
                    else:
                        reporter.emit("NEXT STEP BLOCKED: this action did not meet the role-aware moved-joint readback qualification.")
            except KeyboardInterrupt:
                reporter.emit("Ctrl+C during action; command latch blocked."); latched=True; break
            except Exception as exc:
                message=short_exception(exc); errors_runtime.append(message); reporter.emit(f"action runtime error: {message}")
                latched=True; break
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
    # 120 v1 never moves automatically. The operator may finish at a trial pose,
    # at the captured 119 level-3 reference, or at any staged backoff pose. Session
    # safety is based on gates/latch/error outcomes, not an automatic return.
    session_safe=(initialized and released and not errors_runtime and output_ok and not latched)
    if any(r.transmitted and r.result in HARD_RESULT_STATES for r in records): session_safe=False
    return 0 if session_safe else 1


if __name__ == "__main__":
    raise SystemExit(main())
