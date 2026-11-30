#!/usr/bin/python3.10
"""
115 v1 - G2 LEFT O10 single-joint response characterization (GDK 4.1.5).

Intent
------
Issue exactly one complete 10-position move_ee_pos(JointStates) command for the
LEFT O10_T2 hand. The target for idx37_hand_l_index_pip_joint (ordered index 4)
is fresh current - 0.020 rad; the other nine targets are exact copies of the
same fresh live state. Immediately after transmission, collect timestamped
read-only O10 samples and calculate onset latency, 10-90% rise time, peak
progress, overshoot, settling time, steady-state error, and non-target drift.

PyCharm/direct-run behavior is interactive. The program first completes all
read-only Dry Run and Gate checks. Only after Gate PASS does it prompt in the
console for this exact token:
  EXECUTE_115_SINGLE_JOINT_RESPONSE
Any other input, an empty line, EOF, or Ctrl+C cancels without transmission.

No automatic return command is sent. This program transmits at most one control
command per process. It blocks execution if state, order, limits, target margin,
health, physical stillness, stable mode=1 SERVO status, readable/stable
documented control_mode, payload shape, confirmation, or the fresh-state
recheck fails.
The documented control_mode value is reported but is not forced to 1: GDK 4.1.5
does not document control_mode=1 as a move_ee_pos precondition, and the official
O10 move_ee_pos example does not call set_control_mode(). The source audit also
proves that this process contains no joint_servo_control or set_control_mode
transmission flow.

Document truth source
---------------------
GDK_SDK_4.1.5.md
SHA256: e952f9d0c383c468b7384c46274b12d3059827c2c95ecb0506082a48c49df90d
Python Robot.move_ee_pos() contract:
  * non-blocking and must not be used concurrently with servo control
  * group is left_tool, right_tool, or dual_tool
  * nums == len(states)
  * O10_T2 single-hand payload contains exactly 10 ordered positions
  * return value 0 means success; failures may raise RuntimeError

Important
---------
This is motion-capable software and intentionally commands one finger joint by
-0.020 rad (about -1.146 degrees). Review the printed payload, keep the hand and
workspace clear, and keep an emergency stop available. A successful API return
means the non-blocking command was accepted; post-command sampling checks all
ten O10 positions and writes a CSV trace beside the text report.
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
import time
from dataclasses import dataclass, field
from datetime import datetime
from typing import Any, Dict, List, Mapping, Optional, Sequence, Tuple


PROGRAM_NAME = "115 G2 LEFT O10 SINGLE-JOINT RESPONSE CHARACTERIZATION v1"
SDK_DOCUMENT_NAME = "GDK_SDK_4.1.5.md"
SDK_DOCUMENT_SHA256 = "e952f9d0c383c468b7384c46274b12d3059827c2c95ecb0506082a48c49df90d"

EXPECTED_GROUP = "left_tool"
EXPECTED_COUNT = 10
EXECUTION_TOKEN = "EXECUTE_115_SINGLE_JOINT_RESPONSE"
TARGET_JOINT_INDEX = 4
TARGET_JOINT_NAME = "idx37_hand_l_index_pip_joint"
COMMAND_DELTA_RAD = -0.020
REQUIRED_TARGET_LIMIT_MARGIN_RAD = 0.010

DEFAULT_RETRIES = 10
DEFAULT_RETRY_INTERVAL_SECONDS = 0.5
DEFAULT_COUNTDOWN_SECONDS = 5
DEFAULT_VERIFY_TIMEOUT_SECONDS = 4.0
DEFAULT_SAMPLE_INTERVAL_SECONDS = 0.050
MIN_RESPONSE_SAMPLES = 12
TARGET_TOLERANCE_RAD = 0.010
ONSET_FRACTION = 0.10
RISE_LOW_FRACTION = 0.10
RISE_HIGH_FRACTION = 0.90
SETTLE_BAND_RAD = 0.005
SETTLE_CONSECUTIVE_SAMPLES = 5
STEADY_STATE_WINDOW_SAMPLES = 5
FRESHNESS_TOLERANCE_RAD = 0.003
MAX_STILL_VELOCITY_RAD_S = 0.050
MAX_FRAME_LINEAR_VELOCITY_M_S = 0.020
MAX_FRAME_ANGULAR_VELOCITY_RAD_S = 0.050
MOTION_STATUS_SAMPLE_COUNT = 3
MOTION_STATUS_SAMPLE_INTERVAL_SECONDS = 0.10
MOTION_MODE_MAP = {0: "STOP", 1: "SERVO", 2: "PLANNING"}
CONTROL_MODE_MAP = {
    1: "JOINT_POSITION_PD_TRAJECTORY",
    2: "CARTESIAN_IMPEDANCE",
    3: "JOINT_IMPEDANCE",
}
CONTROL_MODE_NOT_EXPOSED = "NOT_EXPOSED_BY_BINDING"
DEFAULT_GDK_ENV = Path.home() / ".cache/agibot/app/env.sh"
OFFICIAL_PYTHON = Path("/usr/bin/python3.10")
BOOTSTRAP_MARKER = "AGIBOT_GDK_ENV_RESTARTED_FOR_115_V1"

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
LIMITS: Dict[str, Tuple[float, float]] = {
    name: (minimum, maximum) for name, minimum, maximum in LEFT_O10_CONTRACT
}

READ_ONLY_ROBOT_METHODS = frozenset({"get_end_state", "get_motion_control_status"})
CONTROL_METHODS = frozenset(
    {
        "move_ee_pos",
        "move_end_effector_joint",
        "joint_control_request",
        "joint_servo_control",
        "arm_joint_servo_control",
        "end_effector_pose_control",
        "move_arm",
        "move_joints",
        "move_joint",
        "move_pose",
        "set_control_mode",
        "switch_end_pose_control_frame",
        "stop_motion",
        "emergency_stop",
    }
)
NO_DEFAULT = object()
MISSING = object()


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
class CommandOutcome:
    requested: bool = False
    transmitted: bool = False
    api_return: Any = None
    api_accepted: bool = False
    target_observed: bool = False
    observed_positions: Optional[List[float]] = None
    verification_error: Optional[str] = None
    response_samples: List["ResponseSample"] = field(default_factory=list)
    response_metrics: Optional["ResponseMetrics"] = None


@dataclass
class ResponseSample:
    elapsed_seconds: float
    positions: List[float]
    velocities: List[float]
    target_errors: List[float]
    valid: bool
    note: str = ""


@dataclass
class ResponseMetrics:
    sample_count: int
    duration_seconds: float
    initial_position: float
    target_position: float
    command_delta: float
    final_position: float
    steady_state_position: float
    steady_state_error: float
    peak_progress_fraction: float
    overshoot_rad: float
    onset_latency_seconds: Optional[float]
    rise_time_10_90_seconds: Optional[float]
    settling_time_seconds: Optional[float]
    max_abs_target_joint_velocity: float
    max_non_target_drift_rad: float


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
    """Require one explicit move call and reject every other control call path."""

    def __init__(self) -> None:
        self.control_calls: List[Tuple[int, str]] = []
        self.robot_calls: List[Tuple[int, str]] = []
        self.literal_getattr_controls: List[Tuple[int, str]] = []
        self.dynamic_robot_dispatch: List[int] = []

    @staticmethod
    def call_name(func: ast.AST) -> Optional[str]:
        if isinstance(func, ast.Name):
            return func.id
        if isinstance(func, ast.Attribute):
            return func.attr
        return None

    def visit_Call(self, node: ast.Call) -> Any:
        name = self.call_name(node.func)
        if name in CONTROL_METHODS:
            self.control_calls.append((node.lineno, str(name)))
        if isinstance(node.func, ast.Attribute):
            base = node.func.value
            if isinstance(base, ast.Name) and base.id == "robot":
                self.robot_calls.append((node.lineno, node.func.attr))
        if isinstance(node.func, ast.Name) and node.func.id == "getattr":
            if len(node.args) >= 2:
                owner = node.args[0]
                literal = node.args[1]
                if isinstance(literal, ast.Constant) and isinstance(literal.value, str):
                    if literal.value in CONTROL_METHODS:
                        self.literal_getattr_controls.append((node.lineno, literal.value))
                elif isinstance(owner, ast.Name) and owner.id == "robot":
                    self.dynamic_robot_dispatch.append(node.lineno)
        self.generic_visit(node)


def audit_source(path: Path) -> Tuple[bool, List[str], str]:
    try:
        data = path.read_bytes()
        source = data.decode("utf-8")
        tree = ast.parse(source, filename=str(path))
    except Exception as exc:
        return False, [f"source parse failed: {type(exc).__name__}: {exc}"], ""

    visitor = SourceAudit()
    visitor.visit(tree)
    errors: List[str] = []
    expected_control = [(line, name) for line, name in visitor.control_calls if name == "move_ee_pos"]
    unexpected_control = [(line, name) for line, name in visitor.control_calls if name != "move_ee_pos"]
    if len(expected_control) != 1:
        errors.append(
            f"expected exactly one direct move_ee_pos call, found {len(expected_control)}: "
            f"{expected_control}"
        )
    if unexpected_control:
        errors.append(f"unexpected control calls: {unexpected_control}")
    if visitor.literal_getattr_controls:
        errors.append(f"literal getattr control paths: {visitor.literal_getattr_controls}")
    if visitor.dynamic_robot_dispatch:
        errors.append(
            f"dynamic getattr(robot, ...) paths are forbidden: {visitor.dynamic_robot_dispatch}"
        )

    allowed_robot_calls = READ_ONLY_ROBOT_METHODS | {"move_ee_pos"}
    invalid_robot_calls = [item for item in visitor.robot_calls if item[1] not in allowed_robot_calls]
    if invalid_robot_calls:
        errors.append(f"Robot calls outside allowlist: {invalid_robot_calls}")
    if expected_control and visitor.robot_calls.count(expected_control[0]) != 1:
        errors.append("the move_ee_pos call is not an explicit robot.move_ee_pos call")

    digest = hashlib.sha256(data).hexdigest()
    return not errors, errors, digest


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
            "115-bootstrap",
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
    """Validate the 115 mode/control-mode and physical-stillness contract.

    GDK 4.1.5 labels mode=1 as SERVO. On this G2, that is the stable normal
    controller state while the robot and O10 are physically still. It is not,
    by itself, evidence that a JointServoControl stream is active. Concurrency
    is instead excluded by this program's AST allow-list: the only control call
    is one explicit move_ee_pos(payload); no joint_servo_control call exists.

    The gate requires stable mode=1, finite and still documented frame twists,
    error_code=0, empty collision lists, and a readable/stable control_mode whose
    value is one of the modes documented by GDK 4.1.5. The value is informational:
    115 does not require control_mode=1 and never calls set_control_mode(). A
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
        "115 requires stable mode=1 while physical-stillness and source-concurrency gates pass",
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


def build_target_positions(current: Sequence[float]) -> List[float]:
    """Build one -0.020 rad idx37 step target from one coherent live snapshot."""
    target = [float(value) for value in current]
    if len(target) == EXPECTED_COUNT:
        target[TARGET_JOINT_INDEX] = float(current[TARGET_JOINT_INDEX]) + COMMAND_DELTA_RAD
    return target


def validate_target(
    current: Sequence[float],
    target: Sequence[float],
    gates: GateResult,
    prefix: str,
) -> None:
    gates.add(f"{prefix} current vector count", len(current) == EXPECTED_COUNT, f"actual={len(current)}")
    gates.add(f"{prefix} target vector count", len(target) == EXPECTED_COUNT, f"actual={len(target)}")
    if len(current) != EXPECTED_COUNT or len(target) != EXPECTED_COUNT:
        return

    finite = all(math.isfinite(float(value)) for value in target)
    gates.add(f"{prefix} target values finite", finite, "all finite")

    differences = [float(t) - float(c) for c, t in zip(current, target)]
    changed_indices = [index for index, delta in enumerate(differences) if delta != 0.0]
    target_delta_exact = math.isclose(
        differences[TARGET_JOINT_INDEX],
        COMMAND_DELTA_RAD,
        rel_tol=0.0,
        abs_tol=1e-12,
    )
    other_nine_exact = all(
        target[index] == current[index]
        for index in range(EXPECTED_COUNT)
        if index != TARGET_JOINT_INDEX
    )
    gates.add(
        f"{prefix} exactly one changed joint",
        changed_indices == [TARGET_JOINT_INDEX],
        f"changed_indices={changed_indices}; deltas={differences!r}",
    )
    gates.add(
        f"{prefix} fixed idx37 characterization delta",
        target_delta_exact,
        f"actual={differences[TARGET_JOINT_INDEX]!r}, required={COMMAND_DELTA_RAD!r} rad",
    )
    gates.add(
        f"{prefix} other nine joints unchanged",
        other_nine_exact,
        "exact equality" if other_nine_exact else "one or more non-target joints changed",
    )

    limits_ok = True
    failures: List[str] = []
    for index, (name, minimum, maximum) in enumerate(LEFT_O10_CONTRACT):
        value = float(target[index])
        if not minimum <= value <= maximum:
            limits_ok = False
            failures.append(f"{name}={value} outside [{minimum}, {maximum}]")
    gates.add(
        f"{prefix} all target positions within SDK limits",
        limits_ok,
        "all within limits" if limits_ok else "; ".join(failures),
    )
    target_name, target_minimum, target_maximum = LEFT_O10_CONTRACT[TARGET_JOINT_INDEX]
    target_value = float(target[TARGET_JOINT_INDEX])
    target_margin = min(target_value - target_minimum, target_maximum - target_value)
    gates.add(
        f"{prefix} changed joint limit margin",
        target_name == TARGET_JOINT_NAME
        and target_margin >= REQUIRED_TARGET_LIMIT_MARGIN_RAD,
        f"target={target_value:.12f}, margin={target_margin:.12f}, "
        f"required>={REQUIRED_TARGET_LIMIT_MARGIN_RAD:.12f}",
    )



def build_payload(gdk_module: Any, target: Sequence[float]) -> Any:
    payload = gdk_module.JointStates()
    payload.group = EXPECTED_GROUP
    states = []
    for value in target:
        state = gdk_module.JointState()
        state.position = float(value)
        states.append(state)
    payload.states = states
    payload.nums = len(states)
    return payload


def payload_positions(payload: Any) -> List[float]:
    return [float(read_field(state, "position")) for state in list(read_field(payload, "states"))]


def validate_payload(payload: Any, target: Sequence[float], gates: GateResult, prefix: str) -> None:
    try:
        group = read_field(payload, "group")
        nums = read_field(payload, "nums")
        states = list(read_field(payload, "states"))
        positions = payload_positions(payload)
    except Exception as exc:
        gates.add(f"{prefix} payload structure", False, short_exception(exc))
        return
    gates.add(f"{prefix} payload group", group == EXPECTED_GROUP, f"actual={group!r}")
    gates.add(f"{prefix} payload nums", nums == EXPECTED_COUNT, f"actual={nums!r}")
    gates.add(f"{prefix} payload state count", len(states) == EXPECTED_COUNT, f"actual={len(states)}")
    gates.add(f"{prefix} nums equals states", nums == len(states), f"nums={nums!r}, len={len(states)}")
    gates.add(
        f"{prefix} payload exactly equals target",
        positions == [float(value) for value in target],
        "exact 10-value equality" if positions == [float(value) for value in target] else repr(positions),
    )


def snapshots_fresh(baseline: Snapshot, fresh: Snapshot, gates: GateResult) -> bool:
    names_same = baseline.names == fresh.names == list(EXPECTED_NAMES)
    gates.add("fresh recheck exact joint order", names_same, "exact" if names_same else "changed")
    if len(baseline.positions) != EXPECTED_COUNT or len(fresh.positions) != EXPECTED_COUNT:
        gates.add("fresh recheck drift", False, "invalid vector length")
        return False
    drifts = [abs(a - b) for a, b in zip(baseline.positions, fresh.positions)]
    max_drift = max(drifts)
    stable = max_drift <= FRESHNESS_TOLERANCE_RAD
    gates.add(
        "fresh recheck drift",
        stable,
        f"max_drift={max_drift:.12f} rad, tolerance={FRESHNESS_TOLERANCE_RAD:.12f}",
    )
    return names_same and stable


def emit_snapshot(snapshot: Snapshot, target: Sequence[float], reporter: Reporter, title: str) -> None:
    reporter.section(title)
    reporter.emit(f"controlled : {snapshot.controlled}")
    reporter.emit(f"type       : {snapshot.end_type!r}")
    reporter.emit(
        f"target     : {TARGET_JOINT_NAME} = fresh current {COMMAND_DELTA_RAD:+.6f} rad; "
        "other nine joints copied exactly"
    )
    reporter.emit("idx | joint name                              | current(rad)   | target(rad)    | delta(rad)")
    reporter.emit("-" * 112)
    for index, name in enumerate(snapshot.names):
        current = snapshot.positions[index]
        target_value = float(target[index])
        reporter.emit(
            f"{index:>3} | {name:<39} | {current:>14.9f} | {target_value:>14.9f} | "
            f"{target_value-current:>+11.6f}"
        )


def emit_checks(gates: GateResult, reporter: Reporter, title: str) -> None:
    reporter.section(title)
    for item in gates.checks:
        reporter.emit(f"{'PASS' if item.passed else 'FAIL':4} | {item.name} | {item.detail}")
    for warning in gates.warnings:
        reporter.emit(f"WARN | {warning}")
    reporter.emit(f"gate verdict : {'PASS' if gates.passed else 'FAIL'}")


def transmit_once(robot: Any, payload: Any) -> Any:
    """The one and only control API call in this source file."""
    return robot.move_ee_pos(payload)


def collect_response_samples(
    robot: Any,
    initial_positions: Sequence[float],
    target: Sequence[float],
    timeout_seconds: float,
    sample_interval_seconds: float,
    reporter: Reporter,
    time_origin: Optional[float] = None,
) -> Tuple[bool, List[ResponseSample], Optional[List[float]], Optional[str]]:
    """Collect a bounded read-only response trace after the one control call.

    Sampling never transmits a command. A moving hand is expected during this
    phase, so the normal pre-command stillness gate is recorded but is not used
    to invalidate an otherwise healthy, correctly ordered sample.
    """
    collection_start = time.monotonic()
    start = collection_start if time_origin is None else float(time_origin)
    deadline = collection_start + timeout_seconds
    samples: List[ResponseSample] = []
    last_positions: Optional[List[float]] = None
    last_error: Optional[str] = None
    target_observed = False
    sample_number = 0

    while time.monotonic() <= deadline:
        sample_number += 1
        sample_started = time.monotonic()
        elapsed = sample_started - start
        try:
            value, _ = get_end_state_with_retry(robot, retries=1, interval=0.0)
            local_gates = GateResult()
            snapshot = extract_snapshot(value, local_gates, f"response[{sample_number}]")
            if snapshot is None:
                raise RuntimeError("response snapshot structure invalid")
            last_positions = list(snapshot.positions)
            errors = [
                float(last_positions[index]) - float(target[index])
                for index in range(EXPECTED_COUNT)
            ]
            essential_failures = [
                item.name
                for item in local_gates.checks
                if not item.passed and not item.name.endswith("hand is still")
            ]
            valid = not essential_failures
            note = "" if valid else "failed gates: " + ", ".join(essential_failures)
            samples.append(
                ResponseSample(
                    elapsed_seconds=elapsed,
                    positions=list(snapshot.positions),
                    velocities=list(snapshot.velocities),
                    target_errors=errors,
                    valid=valid,
                    note=note,
                )
            )
            max_error = max((abs(value) for value in errors), default=math.inf)
            non_target_drift = max(
                (
                    abs(snapshot.positions[index] - float(initial_positions[index]))
                    for index in range(EXPECTED_COUNT)
                    if index != TARGET_JOINT_INDEX
                ),
                default=0.0,
            )
            reporter.emit(
                f"response sample {sample_number:03d}: t={elapsed:.4f}s, "
                f"idx37={snapshot.positions[TARGET_JOINT_INDEX]:.9f} rad, "
                f"error={errors[TARGET_JOINT_INDEX]:+.9f} rad, "
                f"velocity={snapshot.velocities[TARGET_JOINT_INDEX]:+.6f} rad/s, "
                f"max_all_error={max_error:.6f} rad, "
                f"max_non_target_drift={non_target_drift:.6f} rad, "
                f"valid={'YES' if valid else 'NO'}"
            )
            if valid and max_error <= TARGET_TOLERANCE_RAD:
                target_observed = True
        except Exception as exc:
            last_error = short_exception(exc)
            samples.append(
                ResponseSample(
                    elapsed_seconds=elapsed,
                    positions=[],
                    velocities=[],
                    target_errors=[],
                    valid=False,
                    note=last_error,
                )
            )
            reporter.emit(
                f"response sample {sample_number:03d}: t={elapsed:.4f}s, read error ({last_error})"
            )

        remaining = sample_interval_seconds - (time.monotonic() - sample_started)
        if remaining > 0:
            time.sleep(remaining)

    valid_count = sum(1 for sample in samples if sample.valid)
    if valid_count < MIN_RESPONSE_SAMPLES:
        last_error = (
            f"insufficient valid response samples: {valid_count}; "
            f"required>={MIN_RESPONSE_SAMPLES}"
        )
    elif not target_observed:
        last_error = last_error or "characterization target not observed before timeout"
    return target_observed, samples, last_positions, last_error


def calculate_response_metrics(
    samples: Sequence[ResponseSample],
    initial_positions: Sequence[float],
    target: Sequence[float],
) -> ResponseMetrics:
    valid_samples = [
        sample
        for sample in samples
        if sample.valid
        and len(sample.positions) == EXPECTED_COUNT
        and len(sample.velocities) == EXPECTED_COUNT
    ]
    if len(valid_samples) < MIN_RESPONSE_SAMPLES:
        raise RuntimeError(
            f"cannot characterize response from {len(valid_samples)} valid samples; "
            f"required>={MIN_RESPONSE_SAMPLES}"
        )

    initial = float(initial_positions[TARGET_JOINT_INDEX])
    target_value = float(target[TARGET_JOINT_INDEX])
    command_delta = target_value - initial
    if not math.isclose(command_delta, COMMAND_DELTA_RAD, rel_tol=0.0, abs_tol=1e-12):
        raise RuntimeError(
            f"characterization command delta mismatch: {command_delta!r} vs {COMMAND_DELTA_RAD!r}"
        )

    progresses = [
        (sample.positions[TARGET_JOINT_INDEX] - initial) / command_delta
        for sample in valid_samples
    ]
    peak_progress = max(progresses)
    onset_time: Optional[float] = None
    rise_low_time: Optional[float] = None
    rise_high_time: Optional[float] = None
    for sample, progress in zip(valid_samples, progresses):
        if onset_time is None and progress >= ONSET_FRACTION:
            onset_time = sample.elapsed_seconds
        if rise_low_time is None and progress >= RISE_LOW_FRACTION:
            rise_low_time = sample.elapsed_seconds
        if rise_high_time is None and progress >= RISE_HIGH_FRACTION:
            rise_high_time = sample.elapsed_seconds

    rise_time = (
        rise_high_time - rise_low_time
        if rise_low_time is not None
        and rise_high_time is not None
        and rise_high_time >= rise_low_time
        else None
    )

    settling_time: Optional[float] = None
    errors = [
        abs(sample.positions[TARGET_JOINT_INDEX] - target_value)
        for sample in valid_samples
    ]
    for index in range(len(valid_samples)):
        enough_samples = index + SETTLE_CONSECUTIVE_SAMPLES <= len(valid_samples)
        if enough_samples and all(error <= SETTLE_BAND_RAD for error in errors[index:]):
            settling_time = valid_samples[index].elapsed_seconds
            break

    steady_window = valid_samples[-STEADY_STATE_WINDOW_SAMPLES:]
    steady_position = sum(
        sample.positions[TARGET_JOINT_INDEX] for sample in steady_window
    ) / len(steady_window)
    max_non_target_drift = max(
        (
            abs(sample.positions[index] - float(initial_positions[index]))
            for sample in valid_samples
            for index in range(EXPECTED_COUNT)
            if index != TARGET_JOINT_INDEX
        ),
        default=0.0,
    )
    max_velocity = max(
        abs(sample.velocities[TARGET_JOINT_INDEX]) for sample in valid_samples
    )

    return ResponseMetrics(
        sample_count=len(valid_samples),
        duration_seconds=valid_samples[-1].elapsed_seconds,
        initial_position=initial,
        target_position=target_value,
        command_delta=command_delta,
        final_position=valid_samples[-1].positions[TARGET_JOINT_INDEX],
        steady_state_position=steady_position,
        steady_state_error=abs(steady_position - target_value),
        peak_progress_fraction=peak_progress,
        overshoot_rad=max(0.0, peak_progress - 1.0) * abs(command_delta),
        onset_latency_seconds=onset_time,
        rise_time_10_90_seconds=rise_time,
        settling_time_seconds=settling_time,
        max_abs_target_joint_velocity=max_velocity,
        max_non_target_drift_rad=max_non_target_drift,
    )


def optional_seconds(value: Optional[float]) -> str:
    return "not observed" if value is None else f"{value:.6f} s"


def emit_response_metrics(metrics: ResponseMetrics, reporter: Reporter) -> None:
    reporter.section("[SINGLE-JOINT RESPONSE METRICS]")
    reporter.emit("time origin                : immediately before move_ee_pos() call")
    reporter.emit(f"valid samples              : {metrics.sample_count}")
    reporter.emit(f"trace duration             : {metrics.duration_seconds:.6f} s")
    reporter.emit(f"initial position           : {metrics.initial_position:.12f} rad")
    reporter.emit(f"target position            : {metrics.target_position:.12f} rad")
    reporter.emit(f"command delta              : {metrics.command_delta:+.12f} rad")
    reporter.emit(f"final position             : {metrics.final_position:.12f} rad")
    reporter.emit(f"steady-state position      : {metrics.steady_state_position:.12f} rad")
    reporter.emit(f"steady-state abs error     : {metrics.steady_state_error:.12f} rad")
    reporter.emit(f"onset latency (10%)        : {optional_seconds(metrics.onset_latency_seconds)}")
    reporter.emit(f"10-90% rise time           : {optional_seconds(metrics.rise_time_10_90_seconds)}")
    reporter.emit(f"settling time (+/-{SETTLE_BAND_RAD:.3f} rad) : {optional_seconds(metrics.settling_time_seconds)}")
    reporter.emit(f"peak normalized progress   : {metrics.peak_progress_fraction:.6f}")
    reporter.emit(f"overshoot                  : {metrics.overshoot_rad:.12f} rad")
    reporter.emit(f"max abs idx37 velocity     : {metrics.max_abs_target_joint_velocity:.9f} rad/s")
    reporter.emit(f"max non-target drift       : {metrics.max_non_target_drift_rad:.12f} rad")


def write_response_csv(
    path: Path,
    samples: Sequence[ResponseSample],
    initial_positions: Sequence[float],
    target: Sequence[float],
) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    header = ["sample", "elapsed_seconds", "valid", "note"]
    for prefix in ("position_rad", "velocity_rad_s", "target_error_rad", "initial_drift_rad"):
        header.extend(f"{prefix}_{index}_{name}" for index, name in enumerate(EXPECTED_NAMES))
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(header)
        for sample_number, sample in enumerate(samples, start=1):
            row: List[Any] = [
                sample_number,
                f"{sample.elapsed_seconds:.9f}",
                "1" if sample.valid else "0",
                sample.note,
            ]
            if len(sample.positions) == EXPECTED_COUNT:
                row.extend(f"{value:.12f}" for value in sample.positions)
                row.extend(f"{value:.12f}" for value in sample.velocities)
                row.extend(f"{value:.12f}" for value in sample.target_errors)
                row.extend(
                    f"{sample.positions[index] - float(initial_positions[index]):.12f}"
                    for index in range(EXPECTED_COUNT)
                )
            else:
                row.extend([""] * (EXPECTED_COUNT * 4))
            writer.writerow(row)


def countdown(seconds: int, reporter: Reporter) -> None:
    reporter.section("[FINAL COUNTDOWN - CTRL+C TO ABORT]")
    for remaining in range(seconds, 0, -1):
        reporter.emit(f"transmission in {remaining} ...")
        time.sleep(1.0)


def confirmation_matches(response: str) -> bool:
    """Accept only exact input; whitespace and case changes intentionally fail."""
    return response == EXECUTION_TOKEN


def request_operator_confirmation(reporter: Reporter) -> bool:
    """Prompt only after Dry Run/Gate PASS; fail safely on all non-exact input."""
    reporter.section("[INTERACTIVE EXECUTION CONFIRMATION]")
    reporter.emit("DRY RUN / PRE-EXECUTION GATES: PASS")
    reporter.emit(
        f"This is a real control call: {TARGET_JOINT_NAME} changes "
        f"{COMMAND_DELTA_RAD:+.6f} rad; the other nine targets remain unchanged."
    )
    reporter.emit("Keep the robot/hand clear and keep the emergency stop available.")
    reporter.emit("Exactly one move_ee_pos(payload) call is permitted; no automatic return.")
    reporter.emit("To execute, type the exact token shown below and press Enter:")
    reporter.emit(EXECUTION_TOKEN)
    reporter.emit("Any other input, empty input, EOF, or Ctrl+C cancels safely.")
    try:
        response = input("confirmation> ")
    except EOFError:
        reporter.emit("Confirmation cancelled: EOF received. No control command will be sent.")
        return False
    except KeyboardInterrupt:
        reporter.emit("")
        reporter.emit("Confirmation cancelled: Ctrl+C received. No control command will be sent.")
        return False

    accepted = confirmation_matches(response)
    if accepted:
        reporter.emit("Exact confirmation token accepted.")
    else:
        reporter.emit("Confirmation did not exactly match. No control command will be sent.")
    return accepted


def make_report_path(report_dir: Optional[str]) -> Path:
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    directory = Path(report_dir).expanduser().resolve() if report_dir else Path(__file__).resolve().parent
    return directory / f"115_g2_left_o10_single_joint_response_characterization_v1_report_{timestamp}.txt"


def make_response_csv_path(report_dir: Optional[str]) -> Path:
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    directory = Path(report_dir).expanduser().resolve() if report_dir else Path(__file__).resolve().parent
    return directory / f"115_g2_left_o10_single_joint_response_characterization_v1_trace_{timestamp}.csv"


class FakeJointState:
    def __init__(self) -> None:
        self.position = 0.0


class FakeJointStates:
    def __init__(self) -> None:
        self.group = ""
        self.states: List[FakeJointState] = []
        self.nums = 0


class FakeGDKRes:
    kSuccess = 0


class FakeGDK:
    JointState = FakeJointState
    JointStates = FakeJointStates
    GDKRes = FakeGDKRes


class FakeVector3:
    """Non-iterable pybind-style Vector3 fixture exposing only x/y/z."""

    def __init__(self, x: float = 0.0, y: float = 0.0, z: float = 0.0) -> None:
        self.x = x
        self.y = y
        self.z = z

    def __iter__(self) -> Any:
        raise TypeError("FakeVector3 deliberately is not iterable")


class FakeTwist:
    def __init__(
        self,
        linear: Optional[Sequence[float]] = None,
        angular: Optional[Sequence[float]] = None,
    ) -> None:
        linear_values = list(linear if linear is not None else (0.0, 0.0, 0.0))
        angular_values = list(angular if angular is not None else (0.0, 0.0, 0.0))
        self.linear = FakeVector3(*linear_values)
        self.angular = FakeVector3(*angular_values)


class FakeMotionStatus:
    def __init__(
        self,
        mode: int = 1,
        control_mode: int = 3,
        error_code: int = 0,
    ) -> None:
        self.mode = mode
        self.control_mode = control_mode
        self.error_code = error_code
        self.error_msg = ""
        self.frame_names = ["arm_l_end_link", "arm_r_end_link"]
        self.twists = [FakeTwist(), FakeTwist()]
        self.collision_pairs_1: List[str] = []
        self.collision_pairs_2: List[str] = []


class FakeRobot:
    def __init__(
        self,
        end_state: Mapping[str, Any],
        motion_mode: int = 1,
        control_mode: int = 3,
    ) -> None:
        self.state = copy.deepcopy(end_state)
        self.motion_status = FakeMotionStatus(mode=motion_mode, control_mode=control_mode)
        self.transmit_count = 0
        self.last_payload: Any = None
        self.initial_read_failure = True
        self.command_target: Optional[List[float]] = None
        self.response_reads = 0
        self.response_gain = 0.42

    def get_end_state(self) -> Mapping[str, Any]:
        if self.initial_read_failure:
            self.initial_read_failure = False
            raise RuntimeError("simulated initial DDS delay")
        if self.command_target is not None:
            self.response_reads += 1
            for index, target_value in enumerate(self.command_target):
                state = self.state["left_end_state"]["end_states"][index]
                before = float(state["position"])
                after = before + self.response_gain * (target_value - before)
                if abs(target_value - after) < 1e-7:
                    after = target_value
                state["position"] = after
                state["velocity"] = (after - before) / DEFAULT_SAMPLE_INTERVAL_SECONDS
        return copy.deepcopy(self.state)

    def get_motion_control_status(self) -> FakeMotionStatus:
        return copy.deepcopy(self.motion_status)

    def move_ee_pos(self, payload: Any) -> int:
        self.transmit_count += 1
        if self.transmit_count > 1:
            raise AssertionError("more than one command attempted")
        self.last_payload = copy.deepcopy(payload)
        self.command_target = payload_positions(payload)
        return 0


def nominal_fake_state() -> Dict[str, Any]:
    positions = [
        -0.41865722656250004,
        0.3403173828125,
        -0.6590505453402951,
        0.0,
        1.2745749022780000,
        1.4768317618717264,
        0.0,
        1.4768317618717264,
        -0.009462890624999998,
        1.4762954914964332,
    ]
    states = [
        {
            "id": index,
            "enable": True,
            "position": position,
            "velocity": 0.0,
            "effort": 0.0,
            "err_code": 0,
        }
        for index, position in enumerate(positions)
    ]
    return {
        "left_end_state": {
            "controlled": True,
            "type": 1,
            "names": list(EXPECTED_NAMES),
            "end_states": states,
        },
        "right_end_state": {
            "controlled": True,
            "type": 1,
            "names": [],
            "end_states": [],
        },
    }


def validate_fake_state(end_state: Mapping[str, Any]) -> bool:
    gates = GateResult()
    snapshot = extract_snapshot(end_state, gates, "test")
    if snapshot is not None:
        target = build_target_positions(snapshot.positions)
        validate_target(snapshot.positions, target, gates, "test")
    return gates.passed


def run_self_test(reporter: Reporter) -> bool:
    reporter.section("[SELF-TEST: SIMULATED SINGLE-JOINT RESPONSE CHARACTERIZATION]")
    source = nominal_fake_state()
    robot = FakeRobot(source)
    gates = GateResult()
    metrics: Optional[ResponseMetrics] = None
    try:
        end_state, attempts = get_end_state_with_retry(robot, 10, 0.0, reporter, "self-test read")
        snapshot = extract_snapshot(end_state, gates, "self-test")
        validate_motion_status(robot, gates, "self-test")
        if snapshot is None:
            raise RuntimeError("nominal snapshot extraction failed")
        target = build_target_positions(snapshot.positions)
        validate_target(snapshot.positions, target, gates, "self-test")
        payload = build_payload(FakeGDK, target)
        validate_payload(payload, target, gates, "self-test")
        command_start = time.monotonic()
        result = transmit_once(robot, payload)
        accepted = result_is_success(FakeGDK, result)
        observed, samples, _, error = collect_response_samples(
            robot,
            snapshot.positions,
            target,
            timeout_seconds=0.25,
            sample_interval_seconds=0.010,
            reporter=reporter,
            time_origin=command_start,
        )
        metrics = calculate_response_metrics(samples, snapshot.positions, target)
        emit_response_metrics(metrics, reporter)
        nominal_pass = (
            gates.passed
            and accepted
            and observed
            and metrics is not None
            and metrics.sample_count >= MIN_RESPONSE_SAMPLES
            and metrics.onset_latency_seconds is not None
            and metrics.rise_time_10_90_seconds is not None
            and metrics.max_non_target_drift_rad == 0.0
            and robot.transmit_count == 1
        )
    except Exception as exc:
        nominal_pass = False
        error = short_exception(exc)

    tests: List[Tuple[str, bool, str]] = [
        (
            "nominal stable mode=1 SERVO response characterization passes",
            nominal_pass,
            error or "mode=1, control_mode=3, physically still, one command, target observed",
        ),
        ("exactly one fake transmission", robot.transmit_count == 1, f"count={robot.transmit_count}"),
        (
            "response trace and metrics produced",
            metrics is not None and nominal_pass,
            error
            or (
                f"samples={metrics.sample_count}, rise={metrics.rise_time_10_90_seconds}"
                if metrics is not None
                else "metrics unavailable"
            ),
        ),
        (
            "no joint_servo_control flow exists",
            not hasattr(robot, "joint_servo_control"),
            "Fake path and AST allow-list contain no servo-stream transmitter",
        ),
        (
            "non-iterable Vector3 x/y/z fixture accepted",
            gates.passed
            and isinstance(robot.motion_status.twists[0].linear, FakeVector3),
            "FakeVector3.__iter__ raises TypeError; parser must use x/y/z attributes",
        ),
    ]

    wrong_order = nominal_fake_state()
    wrong_order["left_end_state"]["names"][3], wrong_order["left_end_state"]["names"][4] = (
        wrong_order["left_end_state"]["names"][4],
        wrong_order["left_end_state"]["names"][3],
    )
    tests.append(("wrong order rejected", not validate_fake_state(wrong_order), ""))

    moving = nominal_fake_state()
    moving["left_end_state"]["end_states"][4]["velocity"] = 0.2
    tests.append(("moving hand rejected", not validate_fake_state(moving), ""))

    unhealthy = nominal_fake_state()
    unhealthy["left_end_state"]["end_states"][4]["err_code"] = 7
    tests.append(("joint error rejected", not validate_fake_state(unhealthy), ""))

    missing_health = nominal_fake_state()
    missing_health["left_end_state"]["end_states"][4].pop("enable")
    tests.append(("missing health field rejected", not validate_fake_state(missing_health), ""))

    out_of_range = nominal_fake_state()
    out_of_range["left_end_state"]["end_states"][4]["position"] = 2.0
    tests.append(("out-of-range source rejected", not validate_fake_state(out_of_range), ""))

    insufficient_margin = nominal_fake_state()
    insufficient_margin["left_end_state"]["end_states"][TARGET_JOINT_INDEX]["position"] = 0.025
    tests.append(
        (
            "idx37 target too close to lower limit rejected",
            not validate_fake_state(insufficient_margin),
            "current=0.025, target=0.005, required margin=0.010 rad",
        )
    )

    status_robot = FakeRobot(nominal_fake_state(), motion_mode=1)
    status_gates = GateResult()
    validate_motion_status(status_robot, status_gates, "test")
    tests.append(("stable documented SERVO mode accepted", status_gates.passed, "mode=1"))

    no_control_mode_robot = FakeRobot(nominal_fake_state(), motion_mode=1)
    delattr(no_control_mode_robot.motion_status, "control_mode")
    no_control_mode_gates = GateResult()
    validate_motion_status(no_control_mode_robot, no_control_mode_gates, "test")
    tests.append(
        (
            "control_mode absent in binding rejected",
            not no_control_mode_gates.passed,
            f"{CONTROL_MODE_NOT_EXPOSED}; fail closed",
        )
    )

    stop_robot = FakeRobot(nominal_fake_state(), motion_mode=0)
    stop_gates = GateResult()
    validate_motion_status(stop_robot, stop_gates, "test")
    tests.append(("STOP mode rejected by 115 normal-state contract", not stop_gates.passed, "mode=0"))

    planning_robot = FakeRobot(nominal_fake_state(), motion_mode=2)
    planning_gates = GateResult()
    validate_motion_status(planning_robot, planning_gates, "test")
    tests.append(("documented PLANNING mode rejected for MoveEEPos", not planning_gates.passed, "mode=2"))

    unknown_robot = FakeRobot(nominal_fake_state(), motion_mode=9)
    unknown_gates = GateResult()
    validate_motion_status(unknown_robot, unknown_gates, "test")
    tests.append(("undocumented motion mode rejected", not unknown_gates.passed, "mode=9"))

    cartesian_impedance_robot = FakeRobot(nominal_fake_state(), motion_mode=1, control_mode=2)
    cartesian_impedance_gates = GateResult()
    validate_motion_status(cartesian_impedance_robot, cartesian_impedance_gates, "test")
    tests.append(("documented control_mode=2 is informational", cartesian_impedance_gates.passed, "control_mode=2"))

    joint_position_robot = FakeRobot(nominal_fake_state(), motion_mode=1, control_mode=1)
    joint_position_gates = GateResult()
    validate_motion_status(joint_position_robot, joint_position_gates, "test")
    tests.append(("documented control_mode=1 is informational", joint_position_gates.passed, "control_mode=1"))

    unknown_control_robot = FakeRobot(nominal_fake_state(), motion_mode=1, control_mode=9)
    unknown_control_gates = GateResult()
    validate_motion_status(unknown_control_robot, unknown_control_gates, "test")
    tests.append(("undocumented control_mode rejected", not unknown_control_gates.passed, "control_mode=9"))

    frame_moving_robot = FakeRobot(nominal_fake_state(), motion_mode=1)
    frame_moving_robot.motion_status.twists[0].linear.x = (
        MAX_FRAME_LINEAR_VELOCITY_M_S + 0.001
    )
    frame_moving_gates = GateResult()
    validate_motion_status(frame_moving_robot, frame_moving_gates, "test")
    tests.append(("moving robot frame rejected", not frame_moving_gates.passed, "linear velocity above limit"))

    status_error_robot = FakeRobot(nominal_fake_state(), motion_mode=1)
    status_error_robot.motion_status.error_code = 7
    status_error_robot.motion_status.error_msg = "simulated motion-controller error"
    status_error_gates = GateResult()
    validate_motion_status(status_error_robot, status_error_gates, "test")
    tests.append(("motion status error rejected", not status_error_gates.passed, "error_code=7"))

    collision_robot = FakeRobot(nominal_fake_state(), motion_mode=1)
    collision_robot.motion_status.collision_pairs_1 = ["link_a/link_b"]
    collision_gates = GateResult()
    validate_motion_status(collision_robot, collision_gates, "test")
    tests.append(("reported collision rejected", not collision_gates.passed, "collision_pairs_1 non-empty"))

    baseline_gates = GateResult()
    baseline = extract_snapshot(nominal_fake_state(), baseline_gates, "base")
    changed_state = nominal_fake_state()
    changed_state["left_end_state"]["end_states"][0]["position"] += 0.01
    fresh_gates = GateResult()
    changed = extract_snapshot(changed_state, fresh_gates, "fresh")
    drift_gates = GateResult()
    drift_rejected = baseline is not None and changed is not None and not snapshots_fresh(baseline, changed, drift_gates)
    tests.append(("stale-state drift rejected", drift_rejected, ""))

    tests.extend(
        [
            (
                "exact interactive token accepted",
                confirmation_matches(EXECUTION_TOKEN),
                EXECUTION_TOKEN,
            ),
            ("empty interactive input rejected", not confirmation_matches(""), ""),
            (
                "whitespace-altered token rejected",
                not confirmation_matches(f" {EXECUTION_TOKEN}"),
                "leading space",
            ),
            (
                "case-altered token rejected",
                not confirmation_matches(EXECUTION_TOKEN.lower()),
                "lowercase",
            ),
            (
                "legacy command-line text rejected",
                not confirmation_matches(f"--execute --confirm {EXECUTION_TOKEN}"),
                "not an exact token",
            ),
        ]
    )

    reporter.section("[SELF-TEST MATRIX]")
    for name, passed, detail in tests:
        reporter.emit(f"{'PASS' if passed else 'FAIL':4} | {name} | {detail}")
    overall = all(passed for _, passed, _ in tests)
    reporter.emit(f"self-test overall : {'PASS' if overall else 'FAIL'}")
    reporter.emit("real GDK imported : NO")
    reporter.emit("real robot commanded : NO")
    return overall


def parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Guarded interactive LEFT O10 idx37 -0.020 rad step-response characterization. "
            "A normal PyCharm Run needs no arguments: Dry Run/Gates run first, "
            "then the console requests the exact execution token."
        )
    )
    parser.add_argument("--retries", type=int, default=DEFAULT_RETRIES)
    parser.add_argument("--retry-interval", type=float, default=DEFAULT_RETRY_INTERVAL_SECONDS)
    parser.add_argument("--countdown", type=int, default=DEFAULT_COUNTDOWN_SECONDS)
    parser.add_argument("--verify-timeout", type=float, default=DEFAULT_VERIFY_TIMEOUT_SECONDS)
    parser.add_argument(
        "--sample-interval",
        type=float,
        default=DEFAULT_SAMPLE_INTERVAL_SECONDS,
        help="Read-only response sampling interval in seconds.",
    )
    parser.add_argument("--gdk-env", default=str(DEFAULT_GDK_ENV))
    parser.add_argument("--skip-env-bootstrap", action="store_true")
    parser.add_argument("--report-dir", default=None)
    parser.add_argument("--no-report", action="store_true")
    parser.add_argument("--self-test", action="store_true", help="Use mocks only; never import the real GDK.")
    args = parser.parse_args(argv)
    if not 1 <= args.retries <= 100:
        parser.error("--retries must be in [1, 100]")
    if not 0.0 <= args.retry_interval <= 60.0:
        parser.error("--retry-interval must be in [0, 60]")
    if not 0 <= args.countdown <= 30:
        parser.error("--countdown must be in [0, 30]")
    if args.countdown < 3 and not args.self_test:
        parser.error("--countdown must be at least 3 seconds for interactive execution")
    if not 0.5 <= args.verify_timeout <= 30.0:
        parser.error("--verify-timeout must be in [0.5, 30]")
    if not 0.02 <= args.sample_interval <= 0.5:
        parser.error("--sample-interval must be in [0.02, 0.5]")
    expected_samples = int(args.verify_timeout / args.sample_interval)
    if expected_samples < MIN_RESPONSE_SAMPLES:
        parser.error(
            f"--verify-timeout/--sample-interval must permit at least {MIN_RESPONSE_SAMPLES} samples"
        )
    return args


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = parse_args(argv)
    reporter = Reporter()
    script_path = Path(__file__).resolve()
    mode = "SELF-TEST" if args.self_test else "INTERACTIVE"

    reporter.section(PROGRAM_NAME)
    reporter.emit(f"script      : {script_path}")
    reporter.emit(f"timestamp   : {datetime.now().isoformat(timespec='seconds')}")
    reporter.emit(f"python      : {sys.version.splitlines()[0]}")
    reporter.emit(f"mode        : {mode}")
    reporter.emit(f"target      : {TARGET_JOINT_NAME}; other 9 joints held at fresh current")
    reporter.emit(
        f"fixed delta : {COMMAND_DELTA_RAD:+.6f} rad "
        f"({math.degrees(COMMAND_DELTA_RAD):+.3f} deg, opening step)"
    )
    reporter.emit("max commands: 1")
    reporter.emit("auto-return : NO")
    reporter.emit(
        f"sampling    : {args.verify_timeout:.3f} s at nominal "
        f"{args.sample_interval:.3f} s intervals"
    )
    reporter.emit(f"SDK truth   : {SDK_DOCUMENT_NAME}")
    reporter.emit(f"SDK SHA256  : {SDK_DOCUMENT_SHA256}")

    reporter.section("[SOURCE CONTROL-PATH AUDIT]")
    audit_ok, audit_errors, source_sha = audit_source(script_path)
    reporter.emit(f"status : {'PASS' if audit_ok else 'FAIL'}")
    reporter.emit(f"source SHA256 : {source_sha or '<unavailable>'}")
    if audit_errors:
        for error in audit_errors:
            reporter.emit(f" - {error}")
    else:
        reporter.emit("Exactly one explicit robot.move_ee_pos(payload) call exists.")
        reporter.emit("No other direct or literal-getattr motion/control call exists.")
        reporter.emit("Read-only Robot calls: get_end_state(), get_motion_control_status().")
        reporter.emit("Concurrent joint_servo_control flow in this process: NONE.")
        reporter.emit(
            "MotionStatus gate: 3 stable samples; mode=1 SERVO; robot frames and LEFT O10 "
            "physically still; control_mode must be readable, documented, and stable; "
            "its value is informational and is never changed by this program."
        )
    if not audit_ok:
        reporter.emit("ABORTED before GDK import/initialization.")
        return 2

    if args.self_test:
        success = run_self_test(reporter)
        reporter.section("115 SUMMARY")
        reporter.emit(f"source control-path audit : {'PASS' if audit_ok else 'FAIL'}")
        reporter.emit(f"simulated motion-path test : {'PASS' if success else 'FAIL'}")
        reporter.emit("real GDK imported : NO")
        reporter.emit("real robot commanded : NO")
        if not args.no_report:
            report_path = make_report_path(args.report_dir)
            report_path.parent.mkdir(parents=True, exist_ok=True)
            reporter.emit(f"Report path: {report_path}")
            reporter.write(report_path)
        return 0 if success else 1

    gdk_module: Any = None
    robot: Any = None
    initialized = False
    released = False
    gates = GateResult()
    outcome = CommandOutcome(requested=False)
    prompt_shown = False
    confirmation_accepted = False
    operator_cancelled = False
    runtime_errors: List[str] = []
    baseline: Optional[Snapshot] = None
    target: Optional[List[float]] = None
    payload: Any = None
    response_csv_path: Optional[Path] = None

    try:
        gdk_module = import_gdk_or_restart(args, reporter)
        reporter.section("[LIVE GDK SESSION]")
        reporter.emit(f"module file : {getattr(gdk_module, '__file__', '<unknown>')}")
        init_result = gdk_module.gdk_init()
        initialized = result_is_success(gdk_module, init_result)
        reporter.emit(f"GDK initialized : {'PASS' if initialized else 'FAIL'} ({init_result!r})")
        if not initialized:
            raise RuntimeError(f"gdk_init returned {init_result!r}")
        robot = gdk_module.Robot()
        reporter.emit(f"Robot created : PASS ({type_name(robot)})")

        reporter.section("[BASELINE READ-ONLY STATE]")
        end_state, _ = get_end_state_with_retry(
            robot, args.retries, args.retry_interval, reporter, "baseline"
        )
        baseline = extract_snapshot(end_state, gates, "baseline")
        validate_motion_status(robot, gates, "baseline")
        if baseline is None:
            raise RuntimeError("baseline snapshot unavailable")

        target = build_target_positions(baseline.positions)
        validate_target(baseline.positions, target, gates, "baseline")
        payload = build_payload(gdk_module, target)
        validate_payload(payload, target, gates, "baseline")
        emit_snapshot(baseline, target, reporter, "[BASELINE + CANDIDATE TARGET]")
        emit_checks(gates, reporter, "[PRE-EXECUTION GATES]")

        if not gates.passed:
            raise RuntimeError("pre-execution gates failed")

        reporter.section("[DRY-RUN COMPLETE]")
        reporter.emit("All read-only Dry Run / pre-execution Gate checks passed.")
        reporter.emit("payload transmitted : NO")
        reporter.emit("motion executed : NO")

        prompt_shown = True
        confirmation_accepted = request_operator_confirmation(reporter)
        outcome.requested = confirmation_accepted
        if not confirmation_accepted:
            operator_cancelled = True
            reporter.section("[SAFE CANCELLATION]")
            reporter.emit("Interactive execution was not confirmed.")
            reporter.emit("command transmitted : NO")
            reporter.emit("motion executed : NO")
        else:
            countdown(args.countdown, reporter)

            reporter.section("[FRESH READ-ONLY RECHECK]")
            fresh_value, _ = get_end_state_with_retry(
                robot, args.retries, args.retry_interval, reporter, "fresh"
            )
            fresh_gates = GateResult()
            fresh = extract_snapshot(fresh_value, fresh_gates, "fresh")
            validate_motion_status(robot, fresh_gates, "fresh")
            if fresh is None:
                raise RuntimeError("fresh snapshot unavailable")
            snapshots_fresh(baseline, fresh, fresh_gates)

            # Rebuild from the fresh state. Only idx37 receives -0.020 rad; the
            # other nine targets are exact copies of this same coherent snapshot.
            fresh_target = build_target_positions(fresh.positions)
            validate_target(fresh.positions, fresh_target, fresh_gates, "fresh")
            fresh_payload = build_payload(gdk_module, fresh_target)
            validate_payload(fresh_payload, fresh_target, fresh_gates, "fresh")
            emit_snapshot(fresh, fresh_target, reporter, "[FRESH TARGET TO BE TRANSMITTED]")
            emit_checks(fresh_gates, reporter, "[FINAL TRANSMISSION GATES]")
            if not fresh_gates.passed:
                raise RuntimeError("final fresh-state transmission gates failed")

            reporter.section("[ONE CONTROL TRANSMISSION]")
            reporter.emit("Calling move_ee_pos exactly once ...")
            outcome.transmitted = True
            command_start = time.monotonic()
            outcome.api_return = transmit_once(robot, fresh_payload)
            command_accepted_time = time.monotonic()
            outcome.api_accepted = result_is_success(gdk_module, outcome.api_return)
            reporter.emit(f"API return : {outcome.api_return!r}")
            reporter.emit(
                f"API call duration : {command_accepted_time - command_start:.6f} s"
            )
            reporter.emit(f"API accepted : {'PASS' if outcome.api_accepted else 'FAIL'}")
            if not outcome.api_accepted:
                raise RuntimeError(f"move_ee_pos returned {outcome.api_return!r}")

            reporter.section("[POST-COMMAND READ-ONLY RESPONSE SAMPLING]")
            observed, samples, positions, verification_error = collect_response_samples(
                robot,
                fresh.positions,
                fresh_target,
                args.verify_timeout,
                args.sample_interval,
                reporter,
                time_origin=command_start,
            )
            outcome.target_observed = observed
            outcome.observed_positions = positions
            outcome.verification_error = verification_error
            outcome.response_samples = samples
            target = fresh_target
            payload = fresh_payload
            if not args.no_report:
                response_csv_path = make_response_csv_path(args.report_dir)
                write_response_csv(response_csv_path, samples, fresh.positions, fresh_target)
                reporter.emit(f"Response CSV path: {response_csv_path}")
            outcome.response_metrics = calculate_response_metrics(
                samples, fresh.positions, fresh_target
            )
            emit_response_metrics(outcome.response_metrics, reporter)
            reporter.emit(f"target observed : {'PASS' if observed else 'FAIL'}")
            if positions is not None:
                post_deltas = [
                    float(after) - float(before)
                    for before, after in zip(fresh.positions, positions)
                ]
                reporter.emit(
                    f"max absolute before/after change : "
                    f"{max((abs(value) for value in post_deltas), default=math.inf):.9f} rad"
                )
                reporter.emit(f"before/after deltas : {post_deltas!r}")
            if verification_error:
                reporter.emit(f"verification detail : {verification_error}")
            if not observed:
                raise RuntimeError(verification_error or "single-joint characterization target not observed")

            post_status_gates = GateResult()
            validate_motion_status(robot, post_status_gates, "post-command")
            emit_checks(post_status_gates, reporter, "[POST-COMMAND MOTION/ERROR STATUS]")
            if not post_status_gates.passed:
                raise RuntimeError("post-command motion/error status gates failed")
    except KeyboardInterrupt:
        runtime_errors.append("KeyboardInterrupt: operator aborted")
        reporter.emit("Operator aborted with Ctrl+C.")
    except Exception as exc:
        runtime_errors.append(short_exception(exc))
        reporter.emit(f"runtime error : {runtime_errors[-1]}")
    finally:
        if initialized and gdk_module is not None:
            try:
                release_result = gdk_module.gdk_release()
                released = result_is_success(gdk_module, release_result)
                reporter.emit(f"GDK released : {'PASS' if released else 'FAIL'} ({release_result!r})")
            except Exception as exc:
                runtime_errors.append("gdk_release: " + short_exception(exc))
                reporter.emit(f"GDK released : FAIL ({runtime_errors[-1]})")

    safe_cancel_success = (
        operator_cancelled
        and audit_ok
        and initialized
        and released
        and gates.passed
        and not runtime_errors
        and payload is not None
        and not outcome.transmitted
    )
    execute_success = (
        confirmation_accepted
        and audit_ok
        and initialized
        and released
        and gates.passed
        and not runtime_errors
        and outcome.transmitted
        and outcome.api_accepted
        and outcome.target_observed
        and outcome.response_metrics is not None
    )
    success = execute_success or safe_cancel_success

    reporter.section("115 SUMMARY")
    reporter.emit(f"mode : {mode}")
    reporter.emit(f"source control-path audit : {'PASS' if audit_ok else 'FAIL'}")
    reporter.emit(f"GDK initialized : {'PASS' if initialized else 'FAIL'}")
    reporter.emit(f"Robot created : {'PASS' if robot is not None else 'FAIL'}")
    reporter.emit(f"baseline validation : {'PASS' if gates.passed else 'FAIL'}")
    reporter.emit(f"payload built : {'PASS' if payload is not None else 'FAIL'}")
    reporter.emit(f"interactive prompt shown : {'YES' if prompt_shown else 'NO'}")
    reporter.emit(f"exact confirmation accepted : {'YES' if confirmation_accepted else 'NO'}")
    reporter.emit(f"command requested : {'YES' if outcome.requested else 'NO'}")
    reporter.emit(f"command transmitted : {'YES' if outcome.transmitted else 'NO'}")
    reporter.emit(f"API accepted : {'YES' if outcome.api_accepted else 'NO'}")
    reporter.emit(f"target observed : {'YES' if outcome.target_observed else 'NO'}")
    reporter.emit(
        f"response characterized : {'YES' if outcome.response_metrics is not None else 'NO'}"
    )
    reporter.emit(
        f"response CSV written : {'YES' if response_csv_path is not None else 'NO'}"
    )
    reporter.emit("automatic return command : NO")
    reporter.emit(f"GDK released : {'PASS' if released else 'FAIL'}")
    if safe_cancel_success:
        reporter.emit("Final verdict: SAFE CANCEL - Dry Run/Gates PASS; no control command sent.")
    elif execute_success:
        reporter.emit(
            "Final verdict: EXECUTION PASS - one idx37 -0.020 rad characterization command "
            "accepted and target observed."
        )
    elif outcome.transmitted and not outcome.target_observed:
        reporter.emit("Final verdict: COMMAND SENT, POST-VERIFICATION FAILED/UNKNOWN.")
        reporter.emit("The hand may have moved. Inspect the robot before any further command.")
    else:
        reporter.emit("Final verdict: BLOCKED/FAILED - no successful 115 completion.")
    for error in runtime_errors:
        reporter.emit(f" - {error}")

    if not args.no_report:
        try:
            report_path = make_report_path(args.report_dir)
            report_path.parent.mkdir(parents=True, exist_ok=True)
            reporter.emit(f"Report path: {report_path}")
            reporter.write(report_path)
        except Exception as exc:
            reporter.emit(f"Report write failed: {short_exception(exc)}")
            success = False

    return 0 if success else 1


if __name__ == "__main__":
    raise SystemExit(main())
