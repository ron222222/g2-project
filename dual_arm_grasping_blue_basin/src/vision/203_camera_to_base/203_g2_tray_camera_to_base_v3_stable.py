#!/usr/bin/python3.10
# -*- coding: utf-8 -*-
"""203 v3 Stable - direct-run Camera-to-Base validation and coordinate-chain diagnosis.

The live TF tree on the target G2 does not publish ``head_camera_link``.  GDK
4.1.5 instead exposes the factory sensor extrinsic
``SensorExtrinsicType.kHeadRGBDToHeadLink3``.  This program builds the explicit
read-only chain:

    kHeadDepth pixel + live kHeadDepth intrinsics
      -> Head RGB-D optical XYZ
      -> SDK factory extrinsic kHeadRGBDToHeadLink3
      -> head_link3
      -> timestamped live TF head_link3 -> base_link
      -> provisional base_link XYZ

With no command-line arguments, the program opens an interactive menu.  The operator can run the SDK/TF probe, the A/B/C physical validation, or a coordinate-chain diagnosis.  The diagnostic mode compares the legacy scaled-RGB-pixel depth lookup with a factory-extrinsic depth-to-color reprojection lookup.

The CLI remains available for engineering automation.  In CLI mode, the default mode is not implicit; choose ``--mode``.

Probe mode reads camera intrinsics, all live TF frame names, the relevant SDK
sensor extrinsics, and the live head_link3/base_link transform;
then writes a JSON calibration report and exits.  It does not load YOLO and it
does not publish an authoritative base point.  ``--mode live`` is deliberately
hard-gated by ``--accept-sdk-head-rgbd-frame`` because GDK names the source as
Head RGB-D rather than explicitly as the HeadDepth optical frame.  The first
live results remain calibration candidates until physically validated.

In live and coordinate-diagnosis modes, A/B/C locks only when a contiguous
multi-frame window is STABLE_READY across center_pixel, depth, camera_xyz and
base_xyz. Invalid frames or detected movement reset the candidate window. A
premature key press reports PHASE_NOT_STABLE and records no phase data. Q or ESC
writes an automatic JSON report with sampling windows, means, medians,
population standard deviations, displacement vectors, and 76 mm scale errors.

Safety boundary: READ ONLY.  Only GDK Camera and TF query objects are created.
No Robot, chassis, arm, waist, gripper, O10, servo, trajectory, or other motion
object is created or called.
"""

from __future__ import annotations

import argparse
import fcntl
import importlib.util
import json
import logging
import math
import os
import signal
import socket
import statistics
import struct
import sys
import time
from collections import deque
from dataclasses import asdict, dataclass
from datetime import datetime
from pathlib import Path
from typing import Any, Deque, Dict, Iterable, List, Mapping, Optional, Sequence, Tuple

# Verified GDK 4.1.5 deployment on the G2 workstation.
EXPECTED_PYTHON = Path("/usr/bin/python3.10")
GDK_PYTHON_ROOT = Path("/home/isaac-workstation/.cache/agibot/app/gdk/lib")
EXPECTED_GDK_INIT = GDK_PYTHON_ROOT / "agibot_gdk" / "__init__.py"
USER_SITE_PACKAGES = Path("/home/isaac-workstation/.local/lib/python3.10/site-packages")
GDK_RUNTIME_DIRS: Tuple[Path, ...] = (
    Path("/home/isaac-workstation/.cache/agibot/app/lib"),
    Path("/home/isaac-workstation/.cache/agibot/app/gdk/build_dep/cpp/x86_64/lib"),
)
AORTA_LOCATOR_PREFIX = "10.42.1."
AORTA_DISCOVERY_URI = "http://10.42.1.101:2379"
AORTA_DISPATCHER_THREAD_NUM = "6"
BOOTSTRAP_MARKER = "G2_GDK415_BOOTSTRAPPED"
SKIP_BOOTSTRAP_ENV = "G2_203_V3_SKIP_GDK_BOOTSTRAP"


class GDKBootstrapConfigurationError(RuntimeError):
    """The verified Python/GDK deployment is absent or cannot be activated."""


class GDKPackageNotFoundError(RuntimeError):
    """The current GDK Python package itself cannot be found."""


class GDKNativeRuntimeLoadError(RuntimeError):
    """The package exists, but a native extension or shared library failed."""


class GDKBindingSourceMismatchError(RuntimeError):
    """Python imported agibot_gdk from an unapproved location."""


class AORTANetworkConfigurationError(GDKBootstrapConfigurationError):
    """The required local 10.42.1.* AORTA interface is absent or ambiguous."""


def _resolved(path: Path) -> Path:
    """Resolve a path without requiring it to exist."""

    return path.expanduser().resolve(strict=False)


def _local_ipv4_addresses() -> Sequence[Tuple[str, str]]:
    """Enumerate Linux interface IPv4 addresses without external commands."""

    found = []
    try:
        interfaces = socket.if_nameindex()
    except OSError as exc:
        raise AORTANetworkConfigurationError(
            f"Unable to enumerate local network interfaces: {exc.__class__.__name__}: {exc}"
        ) from exc

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        for _index, interface_name in interfaces:
            encoded = interface_name.encode("utf-8")[:15]
            request = struct.pack("256s", encoded)
            try:
                response = fcntl.ioctl(probe.fileno(), 0x8915, request)  # SIOCGIFADDR
            except OSError:
                continue
            address = socket.inet_ntoa(response[20:24])
            found.append((interface_name, address))
    return tuple(sorted(set(found), key=lambda item: (item[1], item[0])))


def detect_aorta_locator_ip() -> str:
    """Return the unique local 10.42.1.* IPv4 address or stop explicitly."""

    addresses = _local_ipv4_addresses()
    matches = sorted(
        {address for _interface, address in addresses if address.startswith(AORTA_LOCATOR_PREFIX)}
    )
    observed = ", ".join(f"{name}={address}" for name, address in addresses) or "none"
    if not matches:
        raise AORTANetworkConfigurationError(
            "No local IPv4 address in 10.42.1.* was found; refusing to guess LOCATOR_IP. "
            f"Observed interfaces: {observed}"
        )
    if len(matches) != 1:
        raise AORTANetworkConfigurationError(
            "Multiple local IPv4 addresses in 10.42.1.* were found; LOCATOR_IP is ambiguous "
            f"and no address will be guessed. Matches={matches!r}; observed: {observed}"
        )
    return matches[0]


def validate_active_aorta_environment() -> str:
    """Validate official AORTA settings immediately before importing GDK."""

    locator_ip = detect_aorta_locator_ip()
    required = {
        "LOCATOR_IP": locator_ip,
        "AORTA_DISCOVERY_URI": AORTA_DISCOVERY_URI,
        "AORTA_DISPATCHER_THREAD_NUM": AORTA_DISPATCHER_THREAD_NUM,
    }
    errors = []
    for name, expected in required.items():
        actual = os.environ.get(name, "")
        if actual != expected:
            errors.append(f"{name}={actual!r}, expected={expected!r}")
    if errors:
        raise AORTANetworkConfigurationError(
            "AORTA environment is not the verified configuration before GDK import: "
            + "; ".join(errors)
        )
    return locator_ip


def _expected_environment(locator_ip: Optional[str] = None) -> Dict[str, str]:
    """Return the exact verified GDK 4.1.5 and AORTA process environment."""

    selected_locator_ip = locator_ip if locator_ip is not None else detect_aorta_locator_ip()
    if not selected_locator_ip.startswith(AORTA_LOCATOR_PREFIX):
        raise AORTANetworkConfigurationError(
            f"Invalid LOCATOR_IP {selected_locator_ip!r}; expected a local 10.42.1.* address."
        )
    python_paths = [GDK_PYTHON_ROOT]
    if USER_SITE_PACKAGES.is_dir():
        python_paths.append(USER_SITE_PACKAGES)
    return {
        "PYTHONNOUSERSITE": "1",
        "PYTHONPATH": os.pathsep.join(str(path) for path in python_paths),
        "LD_LIBRARY_PATH": os.pathsep.join(str(path) for path in GDK_RUNTIME_DIRS),
        "LOCATOR_IP": selected_locator_ip,
        "AORTA_DISCOVERY_URI": AORTA_DISCOVERY_URI,
        "AORTA_DISPATCHER_THREAD_NUM": AORTA_DISPATCHER_THREAD_NUM,
    }


def _bootstrap_state_errors(locator_ip: Optional[str] = None) -> Sequence[str]:
    """Describe any mismatch after the one-time re-exec."""

    errors = []
    if _resolved(Path(sys.executable)) != _resolved(EXPECTED_PYTHON):
        errors.append(f"interpreter={sys.executable!r}, expected={str(EXPECTED_PYTHON)!r}")
    if sys.version_info[:2] != (3, 10):
        errors.append(f"python_version={sys.version_info.major}.{sys.version_info.minor}, expected=3.10")
    for name, expected in _expected_environment(locator_ip).items():
        actual = os.environ.get(name, "")
        if actual != expected:
            errors.append(f"{name}={actual!r}, expected={expected!r}")
    return errors


def bootstrap_current_gdk_runtime() -> None:
    """Re-exec once with the verified GDK 4.1.5 interpreter and runtime."""

    if os.environ.get(SKIP_BOOTSTRAP_ENV) == "1":
        return

    locator_ip = detect_aorta_locator_ip()
    missing = []
    if not EXPECTED_PYTHON.is_file():
        missing.append(str(EXPECTED_PYTHON))
    if not EXPECTED_GDK_INIT.is_file():
        missing.append(str(EXPECTED_GDK_INIT))
    missing.extend(str(path) for path in GDK_RUNTIME_DIRS if not path.is_dir())
    if missing:
        raise GDKBootstrapConfigurationError(
            "Verified GDK 4.1.5 runtime path(s) are missing: " + ", ".join(missing)
        )

    if os.environ.get(BOOTSTRAP_MARKER) == "1":
        errors = list(_bootstrap_state_errors(locator_ip))
        if errors:
            raise GDKBootstrapConfigurationError(
                "GDK bootstrap re-exec completed but runtime is still inconsistent: "
                + "; ".join(errors)
            )
        return

    env = os.environ.copy()
    env.update(_expected_environment(locator_ip))
    env[BOOTSTRAP_MARKER] = "1"
    argv = [
        str(EXPECTED_PYTHON),
        "-s",
        str(Path(__file__).resolve()),
        *sys.argv[1:],
    ]
    print(
        "[GDK 4.1.5 bootstrap] Restarting with /usr/bin/python3.10, "
        "user-site disabled, verified binding/runtime paths enabled; "
        f"LOCATOR_IP={locator_ip}; AORTA_DISCOVERY_URI={AORTA_DISCOVERY_URI}; "
        f"AORTA_DISPATCHER_THREAD_NUM={AORTA_DISPATCHER_THREAD_NUM}.",
        file=sys.stderr,
        flush=True,
    )
    try:
        os.execve(str(EXPECTED_PYTHON), argv, env)
    except OSError as exc:
        raise GDKBootstrapConfigurationError(
            f"Unable to start verified GDK Python runtime: {exc.__class__.__name__}: {exc}"
        ) from exc


def _direct_run_needs_gdk(argv: Sequence[str]) -> bool:
    """Keep CLI help usable without robot-network access."""

    return "--help" not in argv and "-h" not in argv


# For live camera mode bootstrap before importing OpenCV/NumPy or GDK native
# extensions.  Importing this module for tests never re-executes the process.
if __name__ == "__main__" and _direct_run_needs_gdk(sys.argv[1:]):
    try:
        bootstrap_current_gdk_runtime()
    except GDKBootstrapConfigurationError as exc:
        print(f"FATAL [{exc.__class__.__name__}]: {exc}", file=sys.stderr, flush=True)
        raise SystemExit(2)

import cv2
import numpy as np

def import_current_gdk() -> Tuple[Any, Path]:
    """Import and verify the approved GDK 4.1.5 Python binding."""

    validate_active_aorta_environment()
    try:
        spec = importlib.util.find_spec("agibot_gdk")
    except (ImportError, OSError) as exc:
        raise GDKNativeRuntimeLoadError(
            "agibot_gdk discovery reached the package but a native dependency failed: "
            f"{exc.__class__.__name__}: {exc}. "
            f"LD_LIBRARY_PATH={os.environ.get('LD_LIBRARY_PATH', '')!r}"
        ) from exc
    if spec is None:
        raise GDKPackageNotFoundError(
            "agibot_gdk package was not found after GDK 4.1.5 bootstrap. "
            f"Expected package: {EXPECTED_GDK_INIT}; "
            f"PYTHONPATH={os.environ.get('PYTHONPATH', '')!r}"
        )
    spec_origin = getattr(spec, "origin", None)
    if not spec_origin or _resolved(Path(spec_origin)) != _resolved(EXPECTED_GDK_INIT):
        raise GDKBindingSourceMismatchError(
            "Refusing agibot_gdk before import because module discovery selected an "
            f"unapproved source: SPEC_ORIGIN={spec_origin!r}; EXPECTED={EXPECTED_GDK_INIT}."
        )

    try:
        import agibot_gdk
    except ModuleNotFoundError as exc:
        if exc.name == "agibot_gdk":
            raise GDKPackageNotFoundError(
                "agibot_gdk package was not found after GDK 4.1.5 bootstrap. "
                f"Expected package: {EXPECTED_GDK_INIT}"
            ) from exc
        raise GDKNativeRuntimeLoadError(
            "agibot_gdk was found, but one of its Python/native dependencies is missing: "
            f"{exc.__class__.__name__}: {exc}. This is a runtime load failure, "
            "not an 'agibot_gdk is not installed' error."
        ) from exc
    except (ImportError, OSError) as exc:
        raise GDKNativeRuntimeLoadError(
            "agibot_gdk was found, but its native runtime could not be loaded: "
            f"{exc.__class__.__name__}: {exc}. "
            f"Expected runtime directories: {[str(path) for path in GDK_RUNTIME_DIRS]}. "
            "Do not fall back to the legacy ~/.local binding or create a .SOVERSION symlink."
        ) from exc
    except Exception as exc:
        raise GDKNativeRuntimeLoadError(
            "agibot_gdk initialization failed while importing the verified package: "
            f"{exc.__class__.__name__}: {exc}"
        ) from exc

    module_file_raw = getattr(agibot_gdk, "__file__", None)
    if not module_file_raw:
        raise GDKBindingSourceMismatchError(
            "Imported agibot_gdk has no __file__; cannot verify binding source."
        )
    module_file = _resolved(Path(module_file_raw))
    expected_file = _resolved(EXPECTED_GDK_INIT)
    if module_file != expected_file:
        raise GDKBindingSourceMismatchError(
            "Refusing unapproved agibot_gdk binding. "
            f"MODULE_FILE={module_file}; EXPECTED={expected_file}. "
            "The legacy ~/.local/lib/python3.10/site-packages binding must not be used."
        )
    return agibot_gdk, module_file


def runtime_diagnostics(module_file: Optional[Path] = None) -> Dict[str, Any]:
    """Return concise, auditable runtime details for the startup log."""

    return {
        "python_executable": sys.executable,
        "python_version": ".".join(str(value) for value in sys.version_info[:3]),
        "python_no_user_site": os.environ.get("PYTHONNOUSERSITE", ""),
        "python_path": os.environ.get("PYTHONPATH", ""),
        "ld_library_path": os.environ.get("LD_LIBRARY_PATH", ""),
        "locator_ip": os.environ.get("LOCATOR_IP", ""),
        "aorta_discovery_uri": os.environ.get("AORTA_DISCOVERY_URI", ""),
        "aorta_dispatcher_thread_num": os.environ.get("AORTA_DISPATCHER_THREAD_NUM", ""),
        "gdk_module_file": str(module_file) if module_file is not None else None,
        "expected_gdk_module_file": str(EXPECTED_GDK_INIT),
        "bootstrap_marker": os.environ.get(BOOTSTRAP_MARKER, ""),
    }

LOGGER = logging.getLogger("g2_vision_203_v3")
PROGRAM = "203_g2_tray_camera_to_base_v3_stable"
GDK_TARGET_VERSION = "4.1.5"
DEFAULT_MODEL_RELATIVE = Path("..") / "201_yolo_detection" / "models" / "tray" / "best.pt"
DEFAULT_CONFIDENCE = 0.50
DEFAULT_CAMERA_TIMEOUT_MS = 1000.0
DEFAULT_INIT_WAIT_S = 2.0
DEFAULT_RETRY_DELAY_S = 0.03
DEFAULT_MAX_SYNC_MS = 80.0
DEFAULT_DEPTH_RADIUS = 6
DEFAULT_MIN_DEPTH_M = 0.15
DEFAULT_MAX_DEPTH_M = 5.0
DEFAULT_MIN_VALID_PIXELS = 12
DEFAULT_MIN_VALID_RATIO = 0.20
DEFAULT_WINDOW_WIDTH = 1600
DEFAULT_WINDOW_HEIGHT = 900
DEFAULT_TARGET_FRAME = "base_link"
DEFAULT_BRIDGE_FRAME = "head_link3"
HEAD_RGBD_EXTRINSIC_ENUM = "kHeadRGBDToHeadLink3"
HEAD_DEPTH_TO_COLOR_ENUM = "kHeadDepthToHeadColor"
DEFAULT_MAX_TF_AGE_MS = 250.0
HEAD_PITCH_JOINT_FUNCTION = "head pitch (look-up/look-down)"
HEAD_ANGLE_PREREQUISITE_DEG = 19.99
DEFAULT_EXPECTED_DISTANCE_MM = 76.0
DEFAULT_MIN_PHASE_SAMPLES = 20
DEFAULT_PHASE_WINDOW_SAMPLES = 30
# Continuous phase-lock gate.  The previously verified product Stable Gate used
# three accepted batches, MAX_STABLE_Z_RANGE_M=0.015 and
# MAX_STABLE_XY_STD_M=0.005.  Stage 203 preserves those physical thresholds but
# strengthens the contract: every frame in one contiguous window must be valid,
# center/depth/camera/base must all be stable, and movement/invalid frames reset
# the candidate window before A/B/C can lock it.
DEFAULT_STABILITY_MIN_DURATION_S = 0.5
DEFAULT_STABILITY_MAX_FRAME_GAP_MS = 500.0
DEFAULT_STABLE_CENTER_STD_PX = 1.5
DEFAULT_STABLE_CENTER_RANGE_PX = 5.0
DEFAULT_STABLE_CENTER_DRIFT_PX = 3.0
DEFAULT_STABLE_DEPTH_STD_M = 0.005
DEFAULT_STABLE_DEPTH_RANGE_M = 0.015
DEFAULT_STABLE_DEPTH_DRIFT_M = 0.006
DEFAULT_STABLE_XYZ_STD_M = 0.005
DEFAULT_STABLE_XYZ_RANGE_M = 0.015
DEFAULT_STABLE_XYZ_DRIFT_M = 0.008
DEFAULT_STEP_CENTER_PX = 4.0
DEFAULT_STEP_DEPTH_M = 0.020
DEFAULT_STEP_XYZ_M = 0.025
DEFAULT_REGISTRATION_SEARCH_RADIUS_PX = 64
DEFAULT_REGISTRATION_PATCH_RADIUS_PX = 3
DEFAULT_MAX_REGISTRATION_RESIDUAL_PX = 3.0
VALIDATION_PHASES = ("A", "B", "C")
_STOP_REQUESTED = False


@dataclass(frozen=True)
class Detection201Input:
    detected: bool
    bbox: Optional[Tuple[int, int, int, int]]
    center_pixel: Optional[Tuple[int, int]]
    confidence: Optional[float]
    reject_reason: Optional[str]


@dataclass(frozen=True)
class DepthStatistics:
    radius_px: int
    raw_pixels: int
    finite_positive_pixels: int
    valid_pixels: int
    valid_ratio: float
    minimum_m: Optional[float]
    p10_m: Optional[float]
    median_m: Optional[float]
    p90_m: Optional[float]
    maximum_m: Optional[float]
    mad_m: Optional[float]
    unit_scale_to_m: Optional[float]
    unit_source: str


@dataclass(frozen=True)
class TrayDepthXYZ202:
    stage: int
    detected: bool
    depth_valid: bool
    camera_x: Optional[float]
    camera_y: Optional[float]
    camera_z: Optional[float]
    confidence: Optional[float]
    bbox_rgb: Optional[Tuple[int, int, int, int]]
    center_rgb: Optional[Tuple[int, int]]
    center_depth: Optional[Tuple[int, int]]
    rgb_size: Tuple[int, int]
    depth_size: Optional[Tuple[int, int]]
    rgb_timestamp_ns: int
    depth_timestamp_ns: Optional[int]
    sync_delta_ms: Optional[float]
    frame_timestamp: float
    frame_timestamp_ns: int
    intrinsics: Optional[Tuple[float, float, float, float]]
    depth_statistics: Optional[DepthStatistics]
    alignment_mode: str
    source_frame: str
    reject_reason: Optional[str]

    def to_json(self) -> str:
        return json.dumps(asdict(self), ensure_ascii=False, separators=(",", ":"))


@dataclass(frozen=True)
class TransformSnapshot:
    """Validated source-frame to target-frame transform used for one result."""

    source_frame: str
    target_frame: str
    query_mode: str
    timestamp_ns: Optional[int]
    age_ms: Optional[float]
    translation: Tuple[float, float, float]
    rotation_xyzw: Tuple[float, float, float, float]
    quaternion_norm: float


@dataclass(frozen=True)
class CalibrationChain:
    """Resolved SDK-static plus live-TF chain used by stage 203 v2."""

    status: str
    conversion_ready: bool
    accepted_for_live: bool
    camera_data_frame: str
    sensor_extrinsic_type: str
    bridge_frame: str
    target_frame: str
    sensor_translation: Optional[Tuple[float, float, float]]
    sensor_rotation_xyzw: Optional[Tuple[float, float, float, float]]
    sensor_quaternion_norm: Optional[float]
    related_live_frames: Tuple[str, ...]
    warnings: Tuple[str, ...]


@dataclass(frozen=True)
class TrayBaseXYZ203:
    """Stage-203 contract: stage-202 evidence plus a validated base_link point."""

    stage: int
    detected: bool
    depth_valid: bool
    tf_valid: bool
    camera_x: Optional[float]
    camera_y: Optional[float]
    camera_z: Optional[float]
    base_x: Optional[float]
    base_y: Optional[float]
    base_z: Optional[float]
    confidence: Optional[float]
    bbox_rgb: Optional[Tuple[int, int, int, int]]
    center_rgb: Optional[Tuple[int, int]]
    center_depth: Optional[Tuple[int, int]]
    rgb_size: Tuple[int, int]
    depth_size: Optional[Tuple[int, int]]
    rgb_timestamp_ns: int
    depth_timestamp_ns: Optional[int]
    sync_delta_ms: Optional[float]
    frame_timestamp: float
    frame_timestamp_ns: int
    intrinsics: Optional[Tuple[float, float, float, float]]
    depth_statistics: Optional[DepthStatistics]
    alignment_mode: str
    camera_data_frame: str
    frame_resolution_method: str
    calibration_status: str
    sensor_extrinsic_type: str
    sensor_extrinsic_translation: Optional[Tuple[float, float, float]]
    sensor_extrinsic_rotation_xyzw: Optional[Tuple[float, float, float, float]]
    bridge_frame: str
    bridge_tf_translation: Optional[Tuple[float, float, float]]
    bridge_tf_rotation_xyzw: Optional[Tuple[float, float, float, float]]
    source_frame: str
    target_frame: str
    tf_query_mode: str
    tf_timestamp_ns: Optional[int]
    tf_age_ms: Optional[float]
    tf_translation: Optional[Tuple[float, float, float]]
    tf_rotation_xyzw: Optional[Tuple[float, float, float, float]]
    tf_quaternion_norm: Optional[float]
    reject_reason: Optional[str]

    def to_json(self) -> str:
        return json.dumps(asdict(self), ensure_ascii=False, separators=(",", ":"))


@dataclass(frozen=True)
class PhysicalValidationSample:
    """Compact accepted sample used by the A/B/C physical-validation report."""

    frame_timestamp_ns: int
    confidence: float
    center_rgb_px: Tuple[float, float]
    depth_m: float
    depth_valid_ratio: float
    depth_mad_m: Optional[float]
    depth_valid_pixels: int
    camera_xyz_m: Tuple[float, float, float]
    base_xyz_m: Tuple[float, float, float]
    sync_delta_ms: Optional[float]
    tf_age_ms: Optional[float]
    bridge_tf_translation_m: Optional[Tuple[float, float, float]]
    composed_tf_translation_m: Optional[Tuple[float, float, float]]


def utc_now_iso() -> str:
    return datetime.utcnow().isoformat(timespec="milliseconds") + "Z"


def scalar_statistics(values: Sequence[float]) -> Optional[Dict[str, float]]:
    """Return deterministic population statistics, or None for an empty series."""

    finite = [float(value) for value in values if math.isfinite(float(value))]
    if not finite:
        return None
    minimum = min(finite)
    maximum = max(finite)
    return {
        "mean": statistics.fmean(finite),
        "median": statistics.median(finite),
        "std_population": statistics.pstdev(finite),
        "minimum": minimum,
        "maximum": maximum,
        "range": maximum - minimum,
    }


def vector_statistics(
    values: Sequence[Sequence[float]], labels: Sequence[str]
) -> Optional[Dict[str, Any]]:
    """Return component-wise population statistics for equal-length vectors."""

    if not values:
        return None
    rows = [tuple(float(component) for component in row) for row in values]
    if any(len(row) != len(labels) for row in rows):
        raise ValueError("Vector width does not match labels")
    columns = list(zip(*rows))
    means = [statistics.fmean(column) for column in columns]
    medians = [statistics.median(column) for column in columns]
    stds = [statistics.pstdev(column) for column in columns]
    minimums = [min(column) for column in columns]
    maximums = [max(column) for column in columns]
    ranges = [maximum - minimum for minimum, maximum in zip(minimums, maximums)]
    return {
        "labels": list(labels),
        "mean": means,
        "median": medians,
        "std_population": stds,
        "minimum": minimums,
        "maximum": maximums,
        "range": ranges,
    }



def timestamp_ns_to_utc_iso(timestamp_ns: Optional[int]) -> Optional[str]:
    if timestamp_ns is None or int(timestamp_ns) <= 0:
        return None
    return datetime.utcfromtimestamp(int(timestamp_ns) / 1_000_000_000.0).isoformat(
        timespec="milliseconds"
    ) + "Z"


def stability_configuration(window_samples: int) -> Dict[str, Any]:
    """Return the fixed direct-run phase-lock contract and its provenance."""

    return {
        "required_consecutive_frames": int(window_samples),
        "minimum_window_duration_s": DEFAULT_STABILITY_MIN_DURATION_S,
        "maximum_frame_gap_ms": DEFAULT_STABILITY_MAX_FRAME_GAP_MS,
        "center_pixel": {
            "maximum_component_std_px": DEFAULT_STABLE_CENTER_STD_PX,
            "maximum_component_range_px": DEFAULT_STABLE_CENTER_RANGE_PX,
            "maximum_first_last_median_shift_px": DEFAULT_STABLE_CENTER_DRIFT_PX,
        },
        "depth": {
            "maximum_std_m": DEFAULT_STABLE_DEPTH_STD_M,
            "maximum_range_m": DEFAULT_STABLE_DEPTH_RANGE_M,
            "maximum_first_last_median_shift_m": DEFAULT_STABLE_DEPTH_DRIFT_M,
        },
        "camera_xyz": {
            "maximum_component_std_m": DEFAULT_STABLE_XYZ_STD_M,
            "maximum_component_range_m": DEFAULT_STABLE_XYZ_RANGE_M,
            "maximum_first_last_median_shift_m": DEFAULT_STABLE_XYZ_DRIFT_M,
        },
        "base_xyz": {
            "maximum_component_std_m": DEFAULT_STABLE_XYZ_STD_M,
            "maximum_component_range_m": DEFAULT_STABLE_XYZ_RANGE_M,
            "maximum_first_last_median_shift_m": DEFAULT_STABLE_XYZ_DRIFT_M,
        },
        "single_frame_movement_reset": {
            "center_pixel_euclidean_px": DEFAULT_STEP_CENTER_PX,
            "depth_m": DEFAULT_STEP_DEPTH_M,
            "camera_xyz_euclidean_m": DEFAULT_STEP_XYZ_M,
            "base_xyz_euclidean_m": DEFAULT_STEP_XYZ_M,
        },
        "reference_implementation": {
            "program": "90_g2_pick_wait_until_product_stable_full_yolo_gdk415_ultra_teaching_zh.py",
            "reused_principles": [
                "consecutive accepted windows; a failed/invalid sample clears accumulation",
                "population standard deviation for spatial stability",
                "median as the locked position estimator",
                "15 mm depth/range ceiling",
                "5 mm XYZ component standard-deviation ceiling",
            ],
            "stage203_strengthening": (
                "The original three-batch gate is expanded to one contiguous multi-frame "
                "window and independently checks center_pixel, depth, camera_xyz and base_xyz."
            ),
        },
        "gdk_4_1_5_contract": {
            "depth_intrinsics": "Camera.get_camera_intrinsic(CameraType.kHeadDepth)",
            "depth_to_color": "TF.get_tf_from_sensor(SensorExtrinsicType.kHeadDepthToHeadColor)",
            "camera_to_head": "TF.get_tf_from_sensor(SensorExtrinsicType.kHeadRGBDToHeadLink3)",
            "live_tf": "TF.lookup_transform[_latest](target, source)",
        },
    }


def _stability_value(sample: Any, key: str) -> Any:
    return sample.get(key) if isinstance(sample, Mapping) else getattr(sample, key)


def _median_vector(rows: Sequence[Sequence[float]]) -> List[float]:
    return [statistics.median(column) for column in zip(*rows)]


def _window_shift(values: Sequence[Any], vector: bool) -> Any:
    width = max(1, len(values) // 4)
    first = values[:width]
    last = values[-width:]
    if vector:
        a = _median_vector(first)
        b = _median_vector(last)
        return [b[index] - a[index] for index in range(len(a))]
    return statistics.median(last) - statistics.median(first)


def assess_continuous_stability(
    samples: Sequence[Any],
    configuration: Mapping[str, Any],
) -> Dict[str, Any]:
    """Assess one contiguous valid window; no semantic gaps are tolerated."""

    required = int(configuration["required_consecutive_frames"])
    reasons: List[Dict[str, Any]] = []
    count = len(samples)
    timestamps = [int(_stability_value(sample, "frame_timestamp_ns")) for sample in samples]
    duration_s = (
        (timestamps[-1] - timestamps[0]) / 1_000_000_000.0 if len(timestamps) >= 2 else 0.0
    )
    gaps_ms = [
        (timestamps[index] - timestamps[index - 1]) / 1_000_000.0
        for index in range(1, len(timestamps))
    ]
    max_gap_ms = max(gaps_ms) if gaps_ms else None
    if count < required:
        reasons.append({"code": "INSUFFICIENT_CONSECUTIVE_FRAMES", "actual": count, "required": required})
    if duration_s < float(configuration["minimum_window_duration_s"]):
        reasons.append({
            "code": "WINDOW_DURATION_TOO_SHORT",
            "actual_s": duration_s,
            "required_s": float(configuration["minimum_window_duration_s"]),
        })
    if any(gap <= 0 for gap in gaps_ms):
        reasons.append({"code": "NON_MONOTONIC_FRAME_TIMESTAMPS"})
    if max_gap_ms is not None and max_gap_ms > float(configuration["maximum_frame_gap_ms"]):
        reasons.append({
            "code": "FRAME_GAP_EXCEEDED",
            "actual_ms": max_gap_ms,
            "limit_ms": float(configuration["maximum_frame_gap_ms"]),
        })

    metrics: Dict[str, Any] = {}
    if samples:
        center = [tuple(float(v) for v in _stability_value(sample, "center_rgb_px")) for sample in samples]
        depth = [float(_stability_value(sample, "depth_m")) for sample in samples]
        camera = [tuple(float(v) for v in _stability_value(sample, "camera_xyz_m")) for sample in samples]
        base = [tuple(float(v) for v in _stability_value(sample, "base_xyz_m")) for sample in samples]
        center_stats = vector_statistics(center, ("u", "v"))
        depth_stats = scalar_statistics(depth)
        camera_stats = vector_statistics(camera, ("x", "y", "z"))
        base_stats = vector_statistics(base, ("x", "y", "z"))
        center_shift = _window_shift(center, True)
        depth_shift = float(_window_shift(depth, False))
        camera_shift = _window_shift(camera, True)
        base_shift = _window_shift(base, True)
        metrics = {
            "center_pixel": {"statistics": center_stats, "first_last_median_shift": center_shift},
            "depth": {"statistics": depth_stats, "first_last_median_shift_m": depth_shift},
            "camera_xyz": {"statistics": camera_stats, "first_last_median_shift_m": camera_shift},
            "base_xyz": {"statistics": base_stats, "first_last_median_shift_m": base_shift},
        }

        def vector_limits(name: str, stats: Mapping[str, Any], shift: Sequence[float], unit: str) -> None:
            rule = configuration[name]
            maximum_std = max(float(v) for v in stats["std_population"])
            maximum_range = max(float(v) for v in stats["range"])
            maximum_shift = max(abs(float(v)) for v in shift)
            std_limit = float(rule[f"maximum_component_std_{unit}"])
            range_limit = float(rule[f"maximum_component_range_{unit}"])
            shift_limit = float(rule[f"maximum_first_last_median_shift_{unit}"])
            if maximum_std > std_limit:
                reasons.append({"code": f"{name.upper()}_STD_EXCEEDED", "actual": maximum_std, "limit": std_limit})
            if maximum_range > range_limit:
                reasons.append({"code": f"{name.upper()}_RANGE_EXCEEDED", "actual": maximum_range, "limit": range_limit})
            if maximum_shift > shift_limit:
                reasons.append({"code": f"{name.upper()}_DRIFT_EXCEEDED", "actual": maximum_shift, "limit": shift_limit})

        vector_limits("center_pixel", center_stats, center_shift, "px")
        depth_rule = configuration["depth"]
        if depth_stats["std_population"] > float(depth_rule["maximum_std_m"]):
            reasons.append({"code": "DEPTH_STD_EXCEEDED", "actual": depth_stats["std_population"], "limit": depth_rule["maximum_std_m"]})
        if depth_stats["range"] > float(depth_rule["maximum_range_m"]):
            reasons.append({"code": "DEPTH_RANGE_EXCEEDED", "actual": depth_stats["range"], "limit": depth_rule["maximum_range_m"]})
        if abs(depth_shift) > float(depth_rule["maximum_first_last_median_shift_m"]):
            reasons.append({"code": "DEPTH_DRIFT_EXCEEDED", "actual": abs(depth_shift), "limit": depth_rule["maximum_first_last_median_shift_m"]})
        vector_limits("camera_xyz", camera_stats, camera_shift, "m")
        vector_limits("base_xyz", base_stats, base_shift, "m")

    stable = count >= required and not reasons
    return {
        "status": "STABLE_READY" if stable else "PHASE_NOT_STABLE",
        "stable": stable,
        "reasons": reasons,
        "consecutive_valid_frames": count,
        "required_consecutive_frames": required,
        "time_window": {
            "first_frame_timestamp_ns": timestamps[0] if timestamps else None,
            "last_frame_timestamp_ns": timestamps[-1] if timestamps else None,
            "start_utc": timestamp_ns_to_utc_iso(timestamps[0]) if timestamps else None,
            "end_utc": timestamp_ns_to_utc_iso(timestamps[-1]) if timestamps else None,
            "duration_s": duration_s,
            "maximum_inter_frame_gap_ms": max_gap_ms,
        },
        "metrics": metrics,
    }


class ContinuousStabilityGate:
    """Maintain only contiguous valid samples and expose an auditable lock state."""

    def __init__(self, window_samples: int) -> None:
        self.configuration = stability_configuration(window_samples)
        self.samples: Deque[Any] = deque(maxlen=int(window_samples))
        self.reset_events: List[Dict[str, Any]] = []
        self.last_assessment = assess_continuous_stability([], self.configuration)

    def reset(self, reason: str, detail: Optional[Mapping[str, Any]] = None) -> None:
        if self.samples or reason != "phase_locked":
            self.reset_events.append({
                "at_utc": utc_now_iso(),
                "reason": reason,
                "discarded_samples": len(self.samples),
                "detail": dict(detail or {}),
            })
            self.reset_events = self.reset_events[-100:]
        self.samples.clear()
        self.last_assessment = assess_continuous_stability([], self.configuration)

    def _movement_jump(self, previous: Any, current: Any) -> Optional[Dict[str, Any]]:
        reset = self.configuration["single_frame_movement_reset"]
        center = vector_magnitude(subtract_vectors(
            _stability_value(current, "center_rgb_px"),
            _stability_value(previous, "center_rgb_px"),
        ))
        depth = abs(float(_stability_value(current, "depth_m")) - float(_stability_value(previous, "depth_m")))
        camera = vector_magnitude(subtract_vectors(
            _stability_value(current, "camera_xyz_m"),
            _stability_value(previous, "camera_xyz_m"),
        ))
        base = vector_magnitude(subtract_vectors(
            _stability_value(current, "base_xyz_m"),
            _stability_value(previous, "base_xyz_m"),
        ))
        values = {
            "center_step_px": center,
            "depth_step_m": depth,
            "camera_xyz_step_m": camera,
            "base_xyz_step_m": base,
        }
        exceeded = (
            center > float(reset["center_pixel_euclidean_px"])
            or depth > float(reset["depth_m"])
            or camera > float(reset["camera_xyz_euclidean_m"])
            or base > float(reset["base_xyz_euclidean_m"])
        )
        return values if exceeded else None

    def record(self, sample: Optional[Any], invalid_reason: str = "invalid_frame") -> bool:
        if sample is None:
            self.reset(invalid_reason)
            return False
        if self.samples:
            jump = self._movement_jump(self.samples[-1], sample)
            if jump is not None:
                self.reset("movement_step_detected", jump)
        self.samples.append(sample)
        self.last_assessment = assess_continuous_stability(list(self.samples), self.configuration)
        return bool(self.last_assessment["stable"])

    def assessment(self) -> Dict[str, Any]:
        self.last_assessment = assess_continuous_stability(list(self.samples), self.configuration)
        return self.last_assessment

    def stable_snapshot(self) -> Tuple[Optional[List[Any]], Dict[str, Any]]:
        assessment = self.assessment()
        return (list(self.samples) if assessment["stable"] else None), assessment

def subtract_vectors(end: Sequence[float], start: Sequence[float]) -> List[float]:
    if len(end) != len(start):
        raise ValueError("Displacement endpoints have different dimensions")
    return [float(right) - float(left) for left, right in zip(start, end)]


def vector_magnitude(vector: Sequence[float]) -> float:
    return math.sqrt(sum(float(component) ** 2 for component in vector))


def dominant_component(vector: Sequence[float], labels: Sequence[str]) -> Dict[str, Any]:
    if not vector or len(vector) != len(labels):
        raise ValueError("Dominant-component vector does not match labels")
    index = max(range(len(vector)), key=lambda item: abs(float(vector[item])))
    signed_value = float(vector[index])
    return {
        "axis": labels[index],
        "signed_m": signed_value,
        "signed_mm": signed_value * 1000.0,
        "absolute_mm": abs(signed_value) * 1000.0,
        "sign": "positive" if signed_value > 0 else "negative" if signed_value < 0 else "zero",
    }


def distance_error(measured_m: float, expected_mm: float) -> Dict[str, float]:
    """Describe signed and absolute scale error against the configured distance."""

    expected_m = expected_mm / 1000.0
    measured_mm = measured_m * 1000.0
    error_mm = measured_mm - expected_mm
    return {
        "expected_mm": expected_mm,
        "measured_mm": measured_mm,
        "scale_ratio": measured_mm / expected_mm,
        "signed_error_mm": error_mm,
        "absolute_error_mm": abs(error_mm),
        "signed_error_percent": error_mm / expected_mm * 100.0,
        "absolute_error_percent": abs(error_mm) / expected_mm * 100.0,
    }


class PhysicalValidationSession:
    """Snapshot recent stable samples when the operator presses A, B, or C."""

    def __init__(
        self,
        expected_distance_mm: float,
        minimum_phase_samples: int,
        phase_window_samples: int,
    ) -> None:
        self.expected_distance_mm = float(expected_distance_mm)
        self.minimum_phase_samples = int(minimum_phase_samples)
        self.phase_window_samples = int(phase_window_samples)
        self.started_at_utc = utc_now_iso()
        self.ended_at_utc: Optional[str] = None
        self.stop_reason: Optional[str] = None
        self.last_marked_phase: Optional[str] = None
        self.samples: Dict[str, List[PhysicalValidationSample]] = {
            phase: [] for phase in VALIDATION_PHASES
        }
        self.observed_frames: Dict[str, int] = {phase: 0 for phase in VALIDATION_PHASES}
        self.rejected_frames: Dict[str, int] = {phase: 0 for phase in VALIDATION_PHASES}
        self.marks: List[Dict[str, Any]] = []
        self.stability_gate = ContinuousStabilityGate(self.phase_window_samples)
        self.recent_samples = self.stability_gate.samples
        self.phase_lock_rejections: List[Dict[str, Any]] = []
        self.valid_since_last_mark = 0
        self.invalid_since_last_mark = 0

    def activate(self, phase: str) -> Tuple[bool, str]:
        selected = phase.upper()
        if selected not in VALIDATION_PHASES:
            return False, f"unknown phase {phase!r}"
        selected_index = VALIDATION_PHASES.index(selected)
        expected_index = (
            0
            if self.last_marked_phase is None
            else VALIDATION_PHASES.index(self.last_marked_phase) + 1
        )
        if selected_index != expected_index:
            expected = VALIDATION_PHASES[expected_index] if expected_index < len(VALIDATION_PHASES) else "Q"
            return False, f"out-of-order phase {selected}; expected {expected}"
        captured, stability = self.stability_gate.stable_snapshot()
        if captured is None:
            event = {
                "phase": selected,
                "attempted_at_utc": utc_now_iso(),
                "result": "PHASE_NOT_STABLE",
                "assessment": stability,
            }
            self.phase_lock_rejections.append(event)
            reason_codes = [reason["code"] for reason in stability["reasons"]]
            return False, f"PHASE_NOT_STABLE phase {selected}: {reason_codes}"

        self.samples[selected] = captured
        self.observed_frames[selected] = self.valid_since_last_mark + self.invalid_since_last_mark
        self.rejected_frames[selected] = self.invalid_since_last_mark
        self.last_marked_phase = selected
        self.marks.append(
            {
                "phase": selected,
                "marked_at_utc": utc_now_iso(),
                "monotonic_s": time.monotonic(),
                "captured_samples": len(captured),
                "window_capacity_samples": self.phase_window_samples,
                "first_frame_timestamp_ns": captured[0].frame_timestamp_ns,
                "last_frame_timestamp_ns": captured[-1].frame_timestamp_ns,
                "sampling_time_window": stability["time_window"],
                "stability_assessment": stability,
            }
        )
        self.stability_gate.reset("phase_locked", {"phase": selected})
        self.valid_since_last_mark = 0
        self.invalid_since_last_mark = 0
        return True, f"phase {selected} saved from {len(captured)} recent valid samples"

    def record(self, result: TrayBaseXYZ203) -> bool:
        depth_m = (
            result.depth_statistics.median_m
            if result.depth_statistics is not None
            else None
        )
        valid = (
            result.detected
            and result.depth_valid
            and result.tf_valid
            and result.reject_reason is None
            and result.confidence is not None
            and result.center_rgb is not None
            and depth_m is not None
            and result.camera_x is not None
            and result.camera_y is not None
            and result.camera_z is not None
            and result.base_x is not None
            and result.base_y is not None
            and result.base_z is not None
        )
        if not valid:
            self.invalid_since_last_mark += 1
            self.stability_gate.record(None, result.reject_reason or "invalid_depth_tf_detection_frame")
            return False
        sample = PhysicalValidationSample(
            frame_timestamp_ns=result.frame_timestamp_ns,
            confidence=float(result.confidence),
            center_rgb_px=(float(result.center_rgb[0]), float(result.center_rgb[1])),
            depth_m=float(depth_m),
            depth_valid_ratio=float(result.depth_statistics.valid_ratio),
            depth_mad_m=result.depth_statistics.mad_m,
            depth_valid_pixels=int(result.depth_statistics.valid_pixels),
            camera_xyz_m=(float(result.camera_x), float(result.camera_y), float(result.camera_z)),
            base_xyz_m=(float(result.base_x), float(result.base_y), float(result.base_z)),
            sync_delta_ms=result.sync_delta_ms,
            tf_age_ms=result.tf_age_ms,
            bridge_tf_translation_m=result.bridge_tf_translation,
            composed_tf_translation_m=result.tf_translation,
        )
        self.stability_gate.record(sample)
        self.valid_since_last_mark += 1
        return True

    def phase_counts(self) -> Dict[str, int]:
        return {phase: len(self.samples[phase]) for phase in VALIDATION_PHASES}

    def display_state(self) -> Dict[str, Any]:
        next_index = 0 if self.last_marked_phase is None else VALIDATION_PHASES.index(self.last_marked_phase) + 1
        next_phase = VALIDATION_PHASES[next_index] if next_index < len(VALIDATION_PHASES) else None
        stability = self.stability_gate.assessment()
        return {
            "last_marked_phase": self.last_marked_phase,
            "next_phase": next_phase,
            "ready_samples": len(self.recent_samples),
            "window_samples": self.phase_window_samples,
            "stable_status": stability["status"],
            "stable_reasons": [reason["code"] for reason in stability["reasons"]],
            "counts": self.phase_counts(),
        }

    def finish(self, reason: str) -> None:
        if self.ended_at_utc is None:
            self.ended_at_utc = utc_now_iso()
            self.stop_reason = reason

    def _phase_report(self, phase: str) -> Dict[str, Any]:
        samples = self.samples[phase]
        observed = self.observed_frames[phase]
        mark = next((item for item in self.marks if item["phase"] == phase), None)
        return {
            "marked": mark is not None,
            "marked_at_utc": mark["marked_at_utc"] if mark else None,
            "observed_frames": observed,
            "valid_frames_observed": observed - self.rejected_frames[phase],
            "accepted_samples": len(samples),
            "rejected_frames": self.rejected_frames[phase],
            "acceptance_ratio": (
                (observed - self.rejected_frames[phase]) / observed if observed else None
            ),
            "meets_minimum_samples": len(samples) >= self.minimum_phase_samples,
            "first_frame_timestamp_ns": samples[0].frame_timestamp_ns if samples else None,
            "last_frame_timestamp_ns": samples[-1].frame_timestamp_ns if samples else None,
            "sampling_time_window": mark.get("sampling_time_window") if mark else None,
            "stability_assessment_at_lock": mark.get("stability_assessment") if mark else None,
            "statistics": {
                "confidence": scalar_statistics([sample.confidence for sample in samples]),
                "center_rgb_px": vector_statistics(
                    [sample.center_rgb_px for sample in samples], ("u", "v")
                ),
                "depth_m": scalar_statistics([sample.depth_m for sample in samples]),
                "depth_valid_ratio": scalar_statistics([sample.depth_valid_ratio for sample in samples]),
                "depth_mad_m": scalar_statistics([sample.depth_mad_m for sample in samples if sample.depth_mad_m is not None]),
                "depth_valid_pixels": scalar_statistics([sample.depth_valid_pixels for sample in samples]),
                "camera_xyz_m": vector_statistics(
                    [sample.camera_xyz_m for sample in samples], ("x", "y", "z")
                ),
                "base_xyz_m": vector_statistics(
                    [sample.base_xyz_m for sample in samples], ("x", "y", "z")
                ),
                "sync_delta_ms": scalar_statistics(
                    [sample.sync_delta_ms for sample in samples if sample.sync_delta_ms is not None]
                ),
                "tf_age_ms": scalar_statistics(
                    [sample.tf_age_ms for sample in samples if sample.tf_age_ms is not None]
                ),
                "bridge_tf_translation_m": vector_statistics(
                    [sample.bridge_tf_translation_m for sample in samples if sample.bridge_tf_translation_m is not None],
                    ("x", "y", "z"),
                ),
                "composed_tf_translation_m": vector_statistics(
                    [sample.composed_tf_translation_m for sample in samples if sample.composed_tf_translation_m is not None],
                    ("x", "y", "z"),
                ),
            },
        }

    def _displacement_report(
        self,
        start_phase: str,
        end_phase: str,
        expected_motion: str,
        include_scale_error: bool,
    ) -> Dict[str, Any]:
        start_report = self._phase_report(start_phase)
        end_report = self._phase_report(end_phase)
        start_stats = start_report["statistics"]
        end_stats = end_report["statistics"]
        required = ("center_rgb_px", "camera_xyz_m", "base_xyz_m")
        if any(start_stats[key] is None or end_stats[key] is None for key in required):
            return {
                "available": False,
                "from_phase": start_phase,
                "to_phase": end_phase,
                "expected_motion": expected_motion,
                "reason": "one or both phases have no accepted samples",
            }

        pixel = subtract_vectors(
            end_stats["center_rgb_px"]["mean"], start_stats["center_rgb_px"]["mean"]
        )
        camera = subtract_vectors(
            end_stats["camera_xyz_m"]["mean"], start_stats["camera_xyz_m"]["mean"]
        )
        base = subtract_vectors(
            end_stats["base_xyz_m"]["mean"], start_stats["base_xyz_m"]["mean"]
        )
        camera_magnitude = vector_magnitude(camera)
        base_magnitude = vector_magnitude(base)
        camera_dominant = dominant_component(camera, ("x", "y", "z"))
        base_dominant = dominant_component(base, ("x", "y", "z"))
        report: Dict[str, Any] = {
            "available": True,
            "from_phase": start_phase,
            "to_phase": end_phase,
            "expected_motion": expected_motion,
            "center_rgb_displacement_px": {"labels": ["du", "dv"], "vector": pixel},
            "camera_displacement": {
                "labels": ["dx", "dy", "dz"],
                "vector_m": camera,
                "vector_mm": [value * 1000.0 for value in camera],
                "magnitude_m": camera_magnitude,
                "magnitude_mm": camera_magnitude * 1000.0,
                "dominant_component": camera_dominant,
            },
            "base_displacement": {
                "labels": ["dx", "dy", "dz"],
                "vector_m": base,
                "vector_mm": [value * 1000.0 for value in base],
                "magnitude_m": base_magnitude,
                "magnitude_mm": base_magnitude * 1000.0,
                "dominant_component": base_dominant,
            },
        }
        if include_scale_error:
            report["distance_scale_error"] = {
                "method": "Phase-mean displacement versus commanded distance; both Euclidean magnitude and absolute dominant-axis component are reported",
                "camera_xyz_magnitude": distance_error(camera_magnitude, self.expected_distance_mm),
                "base_xyz_magnitude": distance_error(base_magnitude, self.expected_distance_mm),
                "camera_xyz_dominant_axis": {
                    **camera_dominant,
                    **distance_error(abs(camera_dominant["signed_m"]), self.expected_distance_mm),
                },
                "base_xyz_dominant_axis": {
                    **base_dominant,
                    **distance_error(abs(base_dominant["signed_m"]), self.expected_distance_mm),
                },
            }
        return report

    def build_report(
        self,
        args: argparse.Namespace,
        module_file: Optional[Path],
        calibration_chain: Optional[CalibrationChain],
        model_path: Path,
    ) -> Dict[str, Any]:
        phases = {phase: self._phase_report(phase) for phase in VALIDATION_PHASES}
        complete = all(
            phases[phase]["meets_minimum_samples"] for phase in VALIDATION_PHASES
        )
        distance_label = f"{self.expected_distance_mm:g} mm"
        return {
            "program": PROGRAM,
            "stage": 203,
            "mode": "live_physical_validation",
            "created_at_utc": utc_now_iso(),
            "session_started_at_utc": self.started_at_utc,
            "session_ended_at_utc": self.ended_at_utc,
            "stop_reason": self.stop_reason,
            "status": "COMPLETE" if complete else "INCOMPLETE",
            "authoritative_base_xyz": False,
            "safety_boundary": "READ_ONLY_CAMERA_AND_TF_QUERY; NO_ROBOT_ARM_O10_BASE_HEAD_MOTION",
            "gdk_target_version": GDK_TARGET_VERSION,
            "gdk_runtime": runtime_diagnostics(module_file),
            "head_pitch_joint_function": HEAD_PITCH_JOINT_FUNCTION,
            "head_angle_prerequisite_deg": HEAD_ANGLE_PREREQUISITE_DEG,
            "model_path": str(model_path),
            "instructions": {
                "A": "Do not touch the tray. Wait until the window shows STABLE_READY, then press A.",
                "B": f"Move {distance_label} toward image bottom, release the tray completely, wait for STABLE_READY, then press B.",
                "C": f"Move {distance_label} toward image left, release the tray completely, wait for STABLE_READY, then press C.",
                "stop": "Press Q or ESC after C has collected enough samples.",
            },
            "configuration": {
                "expected_distance_mm": self.expected_distance_mm,
                "minimum_phase_samples": self.minimum_phase_samples,
                "phase_window_samples": self.phase_window_samples,
                "standard_deviation": "population standard deviation (ddof=0)",
                "tf_query_mode": args.tf_query_mode,
                "target_frame": args.target_frame,
                "confidence_threshold": args.confidence,
                "continuous_stability_gate": self.stability_gate.configuration,
            },
            "calibration_chain": asdict(calibration_chain) if calibration_chain else None,
            "phase_marks": self.marks,
            "phase_lock_rejections": self.phase_lock_rejections,
            "stability_reset_events": self.stability_gate.reset_events,
            "phases": phases,
            "displacements": {
                "A_to_B": self._displacement_report(
                    "A", "B", f"{distance_label} toward image bottom", True
                ),
                "B_to_C": self._displacement_report(
                    "B", "C", f"{distance_label} toward image left", True
                ),
                "A_to_C_total": self._displacement_report(
                    "A", "C", "combined two-step motion", False
                ),
            },
            "interpretation_notes": [
                "Phase means use accepted detected/depth-valid/TF-valid frames only.",
                f"Positive signed_error_percent means the measured distance is larger than {distance_label}.",
                "This report validates a provisional SDK frame chain and does not authorize motion.",
            ],
        }


def default_validation_report_path() -> Path:
    stamp = datetime.utcnow().strftime("%Y%m%d_%H%M%S_%f")
    return Path(__file__).resolve().parent / "reports" / f"203_physical_validation_{stamp}.json"


def write_validation_report(report: Mapping[str, Any], requested_path: Optional[Path]) -> Path:
    path = requested_path.expanduser().resolve() if requested_path else default_validation_report_path()
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + ".tmp")
    temporary.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    temporary.replace(path)
    return path


def _signal_handler(signum: int, _frame: Any) -> None:
    global _STOP_REQUESTED
    _STOP_REQUESTED = True
    LOGGER.info("Stop requested by signal %s", signum)


def _enum_text(value: Any) -> str:
    name = getattr(value, "name", None)
    return str(name if name is not None else value).upper()


def decode_gdk_color(image: Any) -> np.ndarray:
    if image is None:
        raise ValueError("GDK returned no color image")
    width, height = int(image.width), int(image.height)
    if width <= 0 or height <= 0:
        raise ValueError(f"Invalid color image size: {width}x{height}")
    data = np.asarray(image.data)
    encoding = _enum_text(getattr(image, "encoding", ""))
    color_format = _enum_text(getattr(image, "color_format", ""))
    if "JPEG" in encoding or "JPG" in encoding or "PNG" in encoding:
        decoded = cv2.imdecode(np.asarray(data, dtype=np.uint8).reshape(-1), cv2.IMREAD_COLOR)
        if decoded is None:
            raise ValueError(f"OpenCV failed to decode color image ({encoding})")
        return decoded
    if data.ndim == 1:
        channels = 4 if "RGBA" in color_format or "BGRA" in color_format else 3
        if "GRAY" in color_format:
            channels = 1
        expected = width * height * channels
        if data.size != expected:
            raise ValueError(
                f"Color byte count mismatch: bytes={data.size}, expected={expected}, format={color_format}"
            )
        data = data.reshape((height, width) if channels == 1 else (height, width, channels))
    data = data.astype(np.uint8, copy=False)
    if data.ndim == 2:
        return cv2.cvtColor(data, cv2.COLOR_GRAY2BGR)
    if "RGBA" in color_format:
        return cv2.cvtColor(data, cv2.COLOR_RGBA2BGR)
    if "BGRA" in color_format:
        return cv2.cvtColor(data, cv2.COLOR_BGRA2BGR)
    if "RGB" in color_format and "BGR" not in color_format:
        return cv2.cvtColor(data, cv2.COLOR_RGB2BGR)
    if data.ndim == 3 and data.shape[2] == 3:
        return data
    raise ValueError(f"Unsupported color image shape/format: shape={data.shape}, format={color_format}")


def decode_gdk_depth(image: Any) -> Tuple[np.ndarray, str, int]:
    if image is None:
        raise ValueError("GDK returned no depth image")
    width, height = int(image.width), int(image.height)
    bit_depth = int(getattr(image, "bit_depth", 0))
    color_format = _enum_text(getattr(image, "color_format", ""))
    if width <= 0 or height <= 0:
        raise ValueError(f"Invalid depth image size: {width}x{height}")
    dtype = np.float32 if bit_depth == 32 else np.uint16
    data = np.asarray(image.data)
    if data.ndim == 2:
        depth = data.astype(dtype, copy=False)
    elif data.ndim == 3 and data.shape[2] == 1:
        depth = data[:, :, 0].astype(dtype, copy=False)
    else:
        if data.dtype == np.uint8 and dtype != np.uint8:
            data = np.frombuffer(data.tobytes(), dtype=dtype)
        else:
            data = data.astype(dtype, copy=False).reshape(-1)
        if data.size != width * height:
            raise ValueError(
                f"Depth sample count mismatch: samples={data.size}, expected={width * height}"
            )
        depth = data.reshape((height, width))
    if depth.shape != (height, width):
        raise ValueError(f"Depth metadata/array mismatch: metadata={width}x{height}, array={depth.shape}")
    return depth, color_format, bit_depth


def normalize_class_names(names: Any) -> Dict[int, str]:
    if isinstance(names, Mapping):
        return {int(key): str(value) for key, value in names.items()}
    if isinstance(names, Sequence) and not isinstance(names, (str, bytes, bytearray)):
        return {index: str(value) for index, value in enumerate(names)}
    raise ValueError(f"Unsupported YOLO class metadata: {type(names).__name__}")


def load_tray_model(path: Path) -> Tuple[Any, int]:
    try:
        from ultralytics import YOLO
    except ImportError as exc:
        raise RuntimeError("ultralytics is not installed in /usr/bin/python3.10") from exc
    model = YOLO(str(path))
    names = normalize_class_names(getattr(model, "names", None))
    tray_ids = [class_id for class_id, name in names.items() if name == "tray"]
    if len(names) != 1 or len(tray_ids) != 1:
        raise RuntimeError(f"202 requires the published one-class tray model; classes={names!r}")
    LOGGER.info("Model classes=%s; tray class id=%d", names, tray_ids[0])
    return model, tray_ids[0]


def detect_tray(model: Any, frame: np.ndarray, class_id: int, confidence: float, device: Optional[str]) -> Detection201Input:
    kwargs: Dict[str, Any] = {"conf": confidence, "verbose": False}
    if device:
        kwargs["device"] = device
    results = model.predict(frame, **kwargs)
    if not results:
        raise RuntimeError("YOLO returned no result object")
    boxes = getattr(results[0], "boxes", None)
    if boxes is None or len(boxes) == 0:
        return Detection201Input(False, None, None, None, "no_detection")
    candidates = []
    for box in boxes:
        if int(float(box.cls[0])) != class_id:
            continue
        candidates.append((float(box.conf[0]), [float(value) for value in box.xyxy[0].tolist()]))
    if not candidates:
        return Detection201Input(False, None, None, None, "no_tray_class")
    conf, coords = max(candidates, key=lambda item: item[0])
    height, width = frame.shape[:2]
    x1 = max(0, min(width - 1, int(round(coords[0]))))
    y1 = max(0, min(height - 1, int(round(coords[1]))))
    x2 = max(0, min(width - 1, int(round(coords[2]))))
    y2 = max(0, min(height - 1, int(round(coords[3]))))
    if x2 <= x1 or y2 <= y1:
        return Detection201Input(False, None, None, conf, "invalid_bbox")
    return Detection201Input(True, (x1, y1, x2, y2), ((x1 + x2) // 2, (y1 + y2) // 2), conf, None)


def resolve_depth_scale(depth: np.ndarray, color_format: str, bit_depth: int, mode: str) -> Tuple[float, str]:
    if mode == "m":
        return 1.0, "cli:m"
    if mode == "mm":
        return 0.001, "cli:mm"
    if "Z16" in color_format or bit_depth == 16:
        return 0.001, f"gdk:{color_format or 'bit_depth_16'}"
    finite = depth[np.isfinite(depth) & (depth > 0)]
    if finite.size == 0:
        return 1.0, "auto:no_positive_sample"
    raw_median = float(np.median(finite))
    if raw_median > 20.0:
        return 0.001, f"auto:median_raw={raw_median:.3f}>20"
    return 1.0, f"auto:median_raw={raw_median:.3f}<=20"


def sample_depth(
    depth: np.ndarray,
    u: int,
    v: int,
    radius: int,
    scale_to_m: float,
    unit_source: str,
    min_depth_m: float,
    max_depth_m: float,
    min_valid_pixels: int,
    min_valid_ratio: float,
) -> Tuple[DepthStatistics, bool, Optional[str]]:
    height, width = depth.shape
    x1, x2 = max(0, u - radius), min(width, u + radius + 1)
    y1, y2 = max(0, v - radius), min(height, v + radius + 1)
    patch_raw = depth[y1:y2, x1:x2].astype(np.float64, copy=False).reshape(-1)
    raw_pixels = int(patch_raw.size)
    finite_positive = patch_raw[np.isfinite(patch_raw) & (patch_raw > 0)]
    meters = finite_positive * scale_to_m
    valid = meters[(meters >= min_depth_m) & (meters <= max_depth_m)]
    valid_ratio = float(valid.size / raw_pixels) if raw_pixels else 0.0
    if valid.size:
        median = float(np.median(valid))
        mad = float(np.median(np.abs(valid - median)))
        values = {
            "minimum_m": float(np.min(valid)),
            "p10_m": float(np.percentile(valid, 10)),
            "median_m": median,
            "p90_m": float(np.percentile(valid, 90)),
            "maximum_m": float(np.max(valid)),
            "mad_m": mad,
        }
    else:
        values = {name: None for name in ("minimum_m", "p10_m", "median_m", "p90_m", "maximum_m", "mad_m")}
    stats = DepthStatistics(
        radius_px=radius,
        raw_pixels=raw_pixels,
        finite_positive_pixels=int(finite_positive.size),
        valid_pixels=int(valid.size),
        valid_ratio=valid_ratio,
        unit_scale_to_m=scale_to_m,
        unit_source=unit_source,
        **values,
    )
    if valid.size < min_valid_pixels:
        return stats, False, "too_few_valid_depth_pixels"
    if valid_ratio < min_valid_ratio:
        return stats, False, "depth_valid_ratio_too_low"
    return stats, True, None


def rgb_to_depth_pixel(center: Tuple[int, int], rgb_shape: Sequence[int], depth_shape: Sequence[int]) -> Tuple[int, int]:
    rgb_height, rgb_width = int(rgb_shape[0]), int(rgb_shape[1])
    depth_height, depth_width = int(depth_shape[0]), int(depth_shape[1])
    u = max(0, min(depth_width - 1, int(round(center[0] * depth_width / rgb_width))))
    v = max(0, min(depth_height - 1, int(round(center[1] * depth_height / rgb_height))))
    return u, v


def deproject(u: int, v: int, depth_m: float, intrinsics: Tuple[float, float, float, float]) -> Tuple[float, float, float]:
    fx, fy, cx, cy = intrinsics
    if fx <= 0 or fy <= 0 or depth_m <= 0:
        raise ValueError("Invalid intrinsics or depth for deprojection")
    return ((u - cx) * depth_m / fx, (v - cy) * depth_m / fy, depth_m)


def _finite_tuple(values: Sequence[float], expected: int, label: str) -> Tuple[float, ...]:
    converted = tuple(float(value) for value in values)
    if len(converted) != expected or not all(math.isfinite(value) for value in converted):
        raise ValueError(f"Invalid {label}: {converted!r}")
    return converted


def _transform_components(transform: Any) -> Tuple[Tuple[float, float, float], Tuple[float, float, float, float], float]:
    """Extract, validate, and normalize a GDK Transform."""

    translation = _finite_tuple(
        (
            transform.translation.x,
            transform.translation.y,
            transform.translation.z,
        ),
        3,
        "TF translation",
    )
    rotation = _finite_tuple(
        (
            transform.rotation.x,
            transform.rotation.y,
            transform.rotation.z,
            transform.rotation.w,
        ),
        4,
        "TF quaternion",
    )
    norm = math.sqrt(sum(value * value for value in rotation))
    if norm < 1e-9:
        raise ValueError("TF quaternion has zero norm")
    normalized = tuple(value / norm for value in rotation)
    return (
        (translation[0], translation[1], translation[2]),
        (normalized[0], normalized[1], normalized[2], normalized[3]),
        norm,
    )


def apply_transform(
    point_xyz: Tuple[float, float, float],
    translation: Tuple[float, float, float],
    rotation_xyzw: Tuple[float, float, float, float],
) -> Tuple[float, float, float]:
    """Apply p_target = R(q_target_source) * p_source + t_target_source."""

    px, py, pz = _finite_tuple(point_xyz, 3, "camera point")
    tx, ty, tz = translation
    qx, qy, qz, qw = rotation_xyzw

    # Unit-quaternion rotation matrix.  _transform_components normalized q.
    r00 = 1.0 - 2.0 * (qy * qy + qz * qz)
    r01 = 2.0 * (qx * qy - qz * qw)
    r02 = 2.0 * (qx * qz + qy * qw)
    r10 = 2.0 * (qx * qy + qz * qw)
    r11 = 1.0 - 2.0 * (qx * qx + qz * qz)
    r12 = 2.0 * (qy * qz - qx * qw)
    r20 = 2.0 * (qx * qz - qy * qw)
    r21 = 2.0 * (qy * qz + qx * qw)
    r22 = 1.0 - 2.0 * (qx * qx + qy * qy)

    result = (
        r00 * px + r01 * py + r02 * pz + tx,
        r10 * px + r11 * py + r12 * pz + ty,
        r20 * px + r21 * py + r22 * pz + tz,
    )
    return _finite_tuple(result, 3, "base_link point")  # type: ignore[return-value]


def quaternion_multiply(
    outer_xyzw: Tuple[float, float, float, float],
    inner_xyzw: Tuple[float, float, float, float],
) -> Tuple[float, float, float, float]:
    """Return q_outer * q_inner for composed source-to-target transforms."""

    ax, ay, az, aw = outer_xyzw
    bx, by, bz, bw = inner_xyzw
    result = (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )
    norm = math.sqrt(sum(value * value for value in result))
    if norm < 1e-9:
        raise ValueError("Composed quaternion has zero norm")
    return tuple(value / norm for value in result)  # type: ignore[return-value]


def compose_transform_components(
    outer_translation: Tuple[float, float, float],
    outer_rotation_xyzw: Tuple[float, float, float, float],
    inner_translation: Tuple[float, float, float],
    inner_rotation_xyzw: Tuple[float, float, float, float],
) -> Tuple[Tuple[float, float, float], Tuple[float, float, float, float]]:
    """Compose T_target_mid with T_mid_source and return T_target_source."""

    composed_translation = apply_transform(
        inner_translation,
        outer_translation,
        outer_rotation_xyzw,
    )
    composed_rotation = quaternion_multiply(outer_rotation_xyzw, inner_rotation_xyzw)
    return composed_translation, composed_rotation


def transform_components_dict(transform: Any) -> Dict[str, Any]:
    """Serialize a validated GDK Transform for the probe report."""

    translation, rotation, norm = _transform_components(transform)
    return {
        "translation_m": translation,
        "rotation_xyzw": rotation,
        "raw_quaternion_norm": norm,
    }


def available_tf_frames(tf: Any) -> Tuple[str, ...]:
    """Read the live TF tree once; never invent or silently substitute a frame."""

    names = tuple(sorted({str(name) for name in tf.get_all_frame_names()}))
    if not names:
        raise RuntimeError("Live TF tree returned no frame names")
    return names


def related_tf_frames(names: Sequence[str]) -> Tuple[str, ...]:
    return tuple(
        name for name in names
        if any(token in name.lower() for token in ("head", "camera", "rgb", "depth", "optical", "base"))
    )


def get_sensor_extrinsic(
    tf: Any,
    agibot_gdk: Any,
    enum_name: str,
) -> Tuple[Any, Tuple[float, float, float], Tuple[float, float, float, float], float]:
    """Read one factory-calibrated sensor transform by its exact SDK enum."""

    enum_owner = getattr(agibot_gdk, "SensorExtrinsicType", None)
    if enum_owner is None:
        raise RuntimeError("GDK binding has no SensorExtrinsicType")
    enum_value = getattr(enum_owner, enum_name, None)
    if enum_value is None:
        raise RuntimeError(f"GDK 4.1.5 binding lacks SensorExtrinsicType.{enum_name}")
    transform = tf.get_tf_from_sensor(enum_value)
    translation, rotation, norm = _transform_components(transform)
    if abs(norm - 1.0) > 0.05:
        raise RuntimeError(f"{enum_name} quaternion norm invalid: {norm:.9f}")
    return transform, translation, rotation, norm


def resolve_calibration_chain(
    tf: Any,
    agibot_gdk: Any,
    target_frame: str,
    accept_sdk_head_rgbd_frame: bool,
) -> CalibrationChain:
    """Resolve Head RGB-D -> head_link3 -> target without guessing a TF frame."""

    names = available_tf_frames(tf)
    related = related_tf_frames(names)
    missing = [frame for frame in (DEFAULT_BRIDGE_FRAME, target_frame) if frame not in names]
    warnings = [
        "The SDK enum names the source HeadRGBD, not explicitly HeadDepth optical.",
        "Base XYZ remains a calibration candidate until a physical target check passes.",
    ]
    if missing:
        return CalibrationChain(
            status="LIVE_TF_FRAME_MISSING",
            conversion_ready=False,
            accepted_for_live=False,
            camera_data_frame="kHeadDepth_optical_candidate",
            sensor_extrinsic_type=HEAD_RGBD_EXTRINSIC_ENUM,
            bridge_frame=DEFAULT_BRIDGE_FRAME,
            target_frame=target_frame,
            sensor_translation=None,
            sensor_rotation_xyzw=None,
            sensor_quaternion_norm=None,
            related_live_frames=related,
            warnings=tuple(warnings + [f"Missing live TF frame(s): {missing!r}"]),
        )
    if not bool(tf.can_transform(target_frame, DEFAULT_BRIDGE_FRAME)):
        return CalibrationChain(
            status="LIVE_TF_CHAIN_UNAVAILABLE",
            conversion_ready=False,
            accepted_for_live=False,
            camera_data_frame="kHeadDepth_optical_candidate",
            sensor_extrinsic_type=HEAD_RGBD_EXTRINSIC_ENUM,
            bridge_frame=DEFAULT_BRIDGE_FRAME,
            target_frame=target_frame,
            sensor_translation=None,
            sensor_rotation_xyzw=None,
            sensor_quaternion_norm=None,
            related_live_frames=related,
            warnings=tuple(warnings),
        )
    try:
        _raw, translation, rotation, norm = get_sensor_extrinsic(
            tf, agibot_gdk, HEAD_RGBD_EXTRINSIC_ENUM
        )
    except Exception as exc:
        return CalibrationChain(
            status="SDK_SENSOR_EXTRINSIC_UNAVAILABLE",
            conversion_ready=False,
            accepted_for_live=False,
            camera_data_frame="kHeadDepth_optical_candidate",
            sensor_extrinsic_type=HEAD_RGBD_EXTRINSIC_ENUM,
            bridge_frame=DEFAULT_BRIDGE_FRAME,
            target_frame=target_frame,
            sensor_translation=None,
            sensor_rotation_xyzw=None,
            sensor_quaternion_norm=None,
            related_live_frames=related,
            warnings=tuple(warnings + [f"{exc.__class__.__name__}: {exc}"]),
        )
    return CalibrationChain(
        status=(
            "SDK_CHAIN_ACCEPTED_FOR_PROVISIONAL_LIVE"
            if accept_sdk_head_rgbd_frame
            else "SDK_CHAIN_RESOLVED_REQUIRES_EXPLICIT_ACCEPTANCE"
        ),
        conversion_ready=True,
        accepted_for_live=bool(accept_sdk_head_rgbd_frame),
        camera_data_frame="kHeadDepth_optical_candidate",
        sensor_extrinsic_type=HEAD_RGBD_EXTRINSIC_ENUM,
        bridge_frame=DEFAULT_BRIDGE_FRAME,
        target_frame=target_frame,
        sensor_translation=translation,
        sensor_rotation_xyzw=rotation,
        sensor_quaternion_norm=norm,
        related_live_frames=related,
        warnings=tuple(warnings),
    )


def query_transform_snapshot(
    tf: Any,
    source_frame: str,
    target_frame: str,
    frame_timestamp_ns: int,
    query_mode: str,
    max_tf_age_ms: float,
) -> TransformSnapshot:
    """Query the current robot TF and retain enough evidence to audit the result."""

    if not bool(tf.can_transform(target_frame, source_frame)):
        raise RuntimeError("tf_unavailable")

    if query_mode == "frame":
        transform = tf.lookup_transform(target_frame, source_frame, int(frame_timestamp_ns))
        tf_timestamp_ns: Optional[int] = int(frame_timestamp_ns)
        age_ms: Optional[float] = 0.0
    elif query_mode == "latest":
        response = tf.lookup_transform_latest(target_frame, source_frame, return_timestamp=True)
        if not isinstance(response, tuple) or len(response) != 2:
            raise RuntimeError(f"Unexpected lookup_transform_latest return: {type(response).__name__}")
        transform, raw_timestamp = response
        tf_timestamp_ns = int(raw_timestamp) if raw_timestamp is not None else None
        age_ms = (
            abs(int(frame_timestamp_ns) - tf_timestamp_ns) / 1_000_000.0
            if frame_timestamp_ns > 0 and tf_timestamp_ns is not None and tf_timestamp_ns > 0
            else None
        )
        if age_ms is not None and max_tf_age_ms > 0 and age_ms > max_tf_age_ms:
            raise RuntimeError(
                f"tf_age_exceeded:{age_ms:.3f}ms>{max_tf_age_ms:.3f}ms"
            )
    else:
        raise ValueError(f"Unsupported TF query mode: {query_mode!r}")

    translation, rotation, raw_norm = _transform_components(transform)
    if abs(raw_norm - 1.0) > 0.05:
        raise RuntimeError(f"tf_quaternion_norm_invalid:{raw_norm:.9f}")
    return TransformSnapshot(
        source_frame=source_frame,
        target_frame=target_frame,
        query_mode=query_mode,
        timestamp_ns=tf_timestamp_ns,
        age_ms=age_ms,
        translation=translation,
        rotation_xyzw=rotation,
        quaternion_norm=raw_norm,
    )


def build_stage203_result(
    depth_result: TrayDepthXYZ202,
    calibration_chain: CalibrationChain,
    query_mode: str,
    snapshot: Optional[TransformSnapshot] = None,
    bridge_snapshot: Optional[TransformSnapshot] = None,
    base_xyz: Optional[Tuple[float, float, float]] = None,
    reject_reason: Optional[str] = None,
) -> TrayBaseXYZ203:
    return TrayBaseXYZ203(
        stage=203,
        detected=depth_result.detected,
        depth_valid=depth_result.depth_valid,
        tf_valid=snapshot is not None and base_xyz is not None and reject_reason is None,
        camera_x=depth_result.camera_x,
        camera_y=depth_result.camera_y,
        camera_z=depth_result.camera_z,
        base_x=base_xyz[0] if base_xyz is not None else None,
        base_y=base_xyz[1] if base_xyz is not None else None,
        base_z=base_xyz[2] if base_xyz is not None else None,
        confidence=depth_result.confidence,
        bbox_rgb=depth_result.bbox_rgb,
        center_rgb=depth_result.center_rgb,
        center_depth=depth_result.center_depth,
        rgb_size=depth_result.rgb_size,
        depth_size=depth_result.depth_size,
        rgb_timestamp_ns=depth_result.rgb_timestamp_ns,
        depth_timestamp_ns=depth_result.depth_timestamp_ns,
        sync_delta_ms=depth_result.sync_delta_ms,
        frame_timestamp=depth_result.frame_timestamp,
        frame_timestamp_ns=depth_result.frame_timestamp_ns,
        intrinsics=depth_result.intrinsics,
        depth_statistics=depth_result.depth_statistics,
        alignment_mode=depth_result.alignment_mode,
        camera_data_frame=depth_result.source_frame,
        frame_resolution_method="GDK_4.1.5_SENSOR_EXTRINSIC_PLUS_LIVE_TF",
        calibration_status=calibration_chain.status,
        sensor_extrinsic_type=calibration_chain.sensor_extrinsic_type,
        sensor_extrinsic_translation=calibration_chain.sensor_translation,
        sensor_extrinsic_rotation_xyzw=calibration_chain.sensor_rotation_xyzw,
        bridge_frame=calibration_chain.bridge_frame,
        bridge_tf_translation=bridge_snapshot.translation if bridge_snapshot else None,
        bridge_tf_rotation_xyzw=bridge_snapshot.rotation_xyzw if bridge_snapshot else None,
        source_frame=calibration_chain.camera_data_frame,
        target_frame=calibration_chain.target_frame,
        tf_query_mode=query_mode,
        tf_timestamp_ns=snapshot.timestamp_ns if snapshot else None,
        tf_age_ms=snapshot.age_ms if snapshot else None,
        tf_translation=snapshot.translation if snapshot else None,
        tf_rotation_xyzw=snapshot.rotation_xyzw if snapshot else None,
        tf_quaternion_norm=snapshot.quaternion_norm if snapshot else None,
        reject_reason=reject_reason,
    )


def empty_result(
    detection: Detection201Input,
    rgb_size: Tuple[int, int],
    rgb_timestamp_ns: int,
    reason: str,
    depth_size: Optional[Tuple[int, int]] = None,
    depth_timestamp_ns: Optional[int] = None,
    sync_delta_ms: Optional[float] = None,
    intrinsics: Optional[Tuple[float, float, float, float]] = None,
    stats: Optional[DepthStatistics] = None,
    center_depth: Optional[Tuple[int, int]] = None,
) -> TrayDepthXYZ202:
    return TrayDepthXYZ202(
        stage=202,
        detected=detection.detected,
        depth_valid=False,
        camera_x=None,
        camera_y=None,
        camera_z=None,
        confidence=detection.confidence,
        bbox_rgb=detection.bbox,
        center_rgb=detection.center_pixel,
        center_depth=center_depth,
        rgb_size=rgb_size,
        depth_size=depth_size,
        rgb_timestamp_ns=rgb_timestamp_ns,
        depth_timestamp_ns=depth_timestamp_ns,
        sync_delta_ms=sync_delta_ms,
        frame_timestamp=rgb_timestamp_ns / 1_000_000_000.0,
        frame_timestamp_ns=rgb_timestamp_ns,
        intrinsics=intrinsics,
        depth_statistics=stats,
        alignment_mode="scaled_rgb_pixel_to_nearest_head_depth",
        source_frame="kHeadDepth",
        reject_reason=reason,
    )


def depth_colormap(depth: np.ndarray, min_m: float, max_m: float, scale_to_m: float) -> np.ndarray:
    meters = depth.astype(np.float32) * float(scale_to_m)
    valid = np.isfinite(meters) & (meters >= min_m) & (meters <= max_m)
    normalized = np.zeros(meters.shape, dtype=np.uint8)
    if np.any(valid):
        clipped = np.clip(meters, min_m, max_m)
        normalized[valid] = np.round(255.0 * (clipped[valid] - min_m) / (max_m - min_m)).astype(np.uint8)
    colored = cv2.applyColorMap(255 - normalized, cv2.COLORMAP_TURBO)
    colored[~valid] = (24, 24, 24)
    return colored


def fit_view(image: np.ndarray, target_width: int, target_height: int) -> np.ndarray:
    """Letterbox an image without changing its aspect ratio."""

    source_height, source_width = image.shape[:2]
    scale = min(target_width / source_width, target_height / source_height)
    resized_width = max(1, int(round(source_width * scale)))
    resized_height = max(1, int(round(source_height * scale)))
    interpolation = cv2.INTER_CUBIC if scale > 1.0 else cv2.INTER_AREA
    resized = cv2.resize(image, (resized_width, resized_height), interpolation=interpolation)
    output = np.full((target_height, target_width, 3), (18, 20, 24), dtype=np.uint8)
    x = (target_width - resized_width) // 2
    y = (target_height - resized_height) // 2
    output[y : y + resized_height, x : x + resized_width] = resized
    return output


def render_dashboard203(
    color: np.ndarray,
    depth: Optional[np.ndarray],
    result: TrayBaseXYZ203,
    scale_to_m: float,
    width: int,
    height: int,
    validation_state: Optional[Mapping[str, Any]] = None,
) -> np.ndarray:
    """Render an operator dashboard; display scaling never changes inference data."""

    canvas = np.full((height, width, 3), (24, 27, 32), dtype=np.uint8)
    header, footer = 68, 54
    content_h = height - header - footer
    left_w = int(width * 0.56)
    right_w = width - left_w
    status_color = (55, 220, 80) if result.tf_valid else (65, 80, 240)
    cv2.rectangle(canvas, (0, 0), (width, header), (34, 39, 47), -1)
    cv2.putText(
        canvas,
        "G2 VISION 203 v3  |  SDK CALIBRATION CHAIN  |  PROVISIONAL LIVE",
        (22, 43),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.82,
        (242, 245, 248),
        2,
        cv2.LINE_AA,
    )
    cv2.putText(
        canvas,
        "TF VALID" if result.tf_valid else "TF INVALID",
        (width - 285, 43),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.78,
        status_color,
        2,
        cv2.LINE_AA,
    )

    annotated = color.copy()
    if result.bbox_rgb:
        x1, y1, x2, y2 = result.bbox_rgb
        cv2.rectangle(annotated, (x1, y1), (x2, y2), (40, 255, 40), 2)
    if result.center_rgb:
        cv2.circle(annotated, result.center_rgb, 6, (0, 0, 255), -1)
    color_view = fit_view(annotated, left_w, content_h)
    canvas[header : header + content_h, :left_w] = color_view

    top_h = content_h // 2
    if depth is not None:
        depth_view = depth_colormap(depth, DEFAULT_MIN_DEPTH_M, DEFAULT_MAX_DEPTH_M, scale_to_m)
        if result.center_depth:
            cv2.circle(depth_view, result.center_depth, 7, (255, 255, 255), 2)
        canvas[header : header + top_h, left_w:] = fit_view(depth_view, right_w, top_h)

    panel_y = header + top_h
    cv2.rectangle(canvas, (left_w, panel_y), (width, height - footer), (31, 35, 42), -1)
    camera_xyz = (
        f"({result.camera_x:.4f}, {result.camera_y:.4f}, {result.camera_z:.4f}) m"
        if result.camera_x is not None and result.camera_y is not None and result.camera_z is not None
        else "--"
    )
    base_xyz = (
        f"({result.base_x:.4f}, {result.base_y:.4f}, {result.base_z:.4f}) m"
        if result.base_x is not None and result.base_y is not None and result.base_z is not None
        else "--"
    )
    last_phase = validation_state.get("last_marked_phase") if validation_state else None
    next_phase = validation_state.get("next_phase") if validation_state else None
    ready = validation_state.get("ready_samples", 0) if validation_state else 0
    window = validation_state.get("window_samples", 0) if validation_state else 0
    counts = validation_state.get("counts", {}) if validation_state else {}
    stable_status = validation_state.get("stable_status", "PHASE_NOT_STABLE") if validation_state else "PHASE_NOT_STABLE"
    stable_reasons = validation_state.get("stable_reasons", []) if validation_state else []
    lines = [
        f"Detected       : {result.detected}",
        f"Depth valid    : {result.depth_valid}",
        f"TF valid       : {result.tf_valid}",
        f"Confidence     : {result.confidence if result.confidence is not None else '--'}",
        f"Camera XYZ     : {camera_xyz}",
        f"Base XYZ       : {base_xyz}",
        f"Chain          : HeadRGBD -> {result.bridge_frame} -> {result.target_frame}",
        f"Calibration    : {result.calibration_status}",
        f"Sensor enum    : {result.sensor_extrinsic_type}",
        f"TF query       : {result.tf_query_mode}",
        f"TF age         : {result.tf_age_ms if result.tf_age_ms is not None else '--'} ms",
        f"TF translation : {result.tf_translation or '--'}",
        f"TF quat xyzw   : {result.tf_rotation_xyzw or '--'}",
        f"RGB/depth dt   : {result.sync_delta_ms if result.sync_delta_ms is not None else '--'} ms",
        f"Head prerequisite: {HEAD_ANGLE_PREREQUISITE_DEG:.2f} deg (manual)",
        f"Reject reason  : {result.reject_reason or '--'}",
        f"Validation     : last={last_phase or '--'} next={next_phase or 'Q'} ready={ready}/{window}",
        f"Stable gate    : {stable_status}",
        f"Gate reasons   : {','.join(stable_reasons[:2]) if stable_reasons else '--'}",
        f"Saved samples  : A={counts.get('A', 0)}  B={counts.get('B', 0)}  C={counts.get('C', 0)}",
        "Keys: move -> release -> wait STABLE_READY -> press A/B/C | Q/ESC save",
    ]
    y = panel_y + 28
    for index, line in enumerate(lines):
        color_value = (255, 195, 70) if index in (2, 4, 5, 13) else (220, 228, 236)
        cv2.putText(
            canvas,
            line,
            (left_w + 20, y),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.40,
            color_value,
            1,
            cv2.LINE_AA,
        )
        y += 19

    cv2.rectangle(canvas, (0, height - footer), (width, height), (12, 15, 18), -1)
    cv2.putText(
        canvas,
        "203 v2 READ-ONLY  |  SDK CALIBRATION + CAMERA + TF QUERY  |  NO ROBOT MOTION",
        (24, height - footer + 35),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.62,
        (0, 230, 255),
        2,
        cv2.LINE_AA,
    )
    return canvas


def resolve_model_path(value: Optional[str]) -> Path:
    path = Path(value).expanduser().resolve() if value else (Path(__file__).resolve().parent / DEFAULT_MODEL_RELATIVE).resolve()
    if not path.is_file():
        raise RuntimeError(f"Published tray model does not exist: {path}")
    return path


def get_current_intrinsics(camera: Any, agibot_gdk: Any) -> Tuple[float, float, float, float]:
    intrinsic = camera.get_camera_intrinsic(agibot_gdk.CameraType.kHeadDepth)
    values = tuple(float(value) for value in list(intrinsic.intrinsic)[:4])
    if len(values) != 4 or not all(math.isfinite(value) for value in values):
        raise RuntimeError(f"Invalid live HeadDepth intrinsics: {values!r}")
    if values[0] <= 0 or values[1] <= 0:
        raise RuntimeError(f"Invalid live HeadDepth focal lengths: fx={values[0]}, fy={values[1]}")
    return values


def camera_intrinsic_report(camera: Any, agibot_gdk: Any, camera_type_name: str) -> Dict[str, Any]:
    """Read one camera's factory intrinsics without assuming optional metadata APIs."""

    camera_type = getattr(agibot_gdk.CameraType, camera_type_name, None)
    if camera_type is None:
        return {"available": False, "error": f"CameraType.{camera_type_name} is absent"}
    try:
        intrinsic = camera.get_camera_intrinsic(camera_type)
        values = [float(value) for value in list(intrinsic.intrinsic)]
        distortion = [float(value) for value in list(intrinsic.distortion)]
        if len(values) < 4 or not all(math.isfinite(value) for value in values[:4]):
            raise RuntimeError(f"Invalid intrinsic vector: {values!r}")
        return {
            "available": True,
            "camera_type": camera_type_name,
            "intrinsic_fx_fy_cx_cy": values[:4],
            "distortion": distortion,
        }
    except Exception as exc:
        return {
            "available": False,
            "camera_type": camera_type_name,
            "error": f"{exc.__class__.__name__}: {exc}",
        }


def sensor_extrinsic_probe(tf: Any, agibot_gdk: Any, enum_name: str) -> Dict[str, Any]:
    """Probe one documented GDK 4.1.5 SensorExtrinsicType entry."""

    try:
        transform, translation, rotation, norm = get_sensor_extrinsic(
            tf, agibot_gdk, enum_name
        )
        del transform
        return {
            "available": True,
            "enum": enum_name,
            "translation_m": translation,
            "rotation_xyzw": rotation,
            "raw_quaternion_norm": norm,
        }
    except Exception as exc:
        return {
            "available": False,
            "enum": enum_name,
            "error": f"{exc.__class__.__name__}: {exc}",
        }


def default_probe_report_path() -> Path:
    stamp = datetime.utcnow().strftime("%Y%m%d_%H%M%S")
    return Path(__file__).resolve().parent / "reports" / f"203_frame_calibration_probe_{stamp}.json"


def write_probe_report(report: Mapping[str, Any], requested_path: Optional[Path]) -> Path:
    path = requested_path.expanduser().resolve() if requested_path else default_probe_report_path()
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return path


def run_probe(args: argparse.Namespace) -> int:
    """Collect calibration evidence only; do not load YOLO or emit a base point."""

    agibot_gdk, module_file = import_current_gdk()
    LOGGER.info("GDK runtime=%s", json.dumps(runtime_diagnostics(module_file), ensure_ascii=False))
    initialized = False
    camera = None
    tf = None
    try:
        init_result = agibot_gdk.gdk_init()
        if init_result != agibot_gdk.GDKRes.kSuccess:
            raise RuntimeError(f"GDK initialization failed: {init_result!r}")
        initialized = True
        camera = agibot_gdk.Camera(
            [agibot_gdk.CameraType.kHeadColor, agibot_gdk.CameraType.kHeadDepth]
        )
        tf = agibot_gdk.TF()
        time.sleep(args.init_wait)

        frame_names = available_tf_frames(tf)
        chain = resolve_calibration_chain(
            tf,
            agibot_gdk,
            args.target_frame,
            args.accept_sdk_head_rgbd_frame,
        )
        extrinsic_names = (
            HEAD_RGBD_EXTRINSIC_ENUM,
            HEAD_DEPTH_TO_COLOR_ENUM,
            "kHeadLeftStereoToHeadLink3",
            "kHeadRightStereoToHeadLink3",
            "kHeadLeftFisheyeToHeadLink3",
            "kHeadRightFisheyeToHeadLink3",
            "kHeadBackFisheyeToHeadLink3",
        )
        extrinsic_results = {
            enum_name: sensor_extrinsic_probe(tf, agibot_gdk, enum_name)
            for enum_name in extrinsic_names
        }

        bridge_latest: Optional[Dict[str, Any]] = None
        if DEFAULT_BRIDGE_FRAME in frame_names and args.target_frame in frame_names:
            try:
                response = tf.lookup_transform_latest(
                    args.target_frame, DEFAULT_BRIDGE_FRAME, return_timestamp=True
                )
                if not isinstance(response, tuple) or len(response) != 2:
                    raise RuntimeError(
                        f"Unexpected lookup_transform_latest return: {type(response).__name__}"
                    )
                transform, timestamp_ns = response
                bridge_latest = {
                    "available": True,
                    "source_frame": DEFAULT_BRIDGE_FRAME,
                    "target_frame": args.target_frame,
                    "timestamp_ns": int(timestamp_ns) if timestamp_ns is not None else None,
                    **transform_components_dict(transform),
                }
            except Exception as exc:
                bridge_latest = {
                    "available": False,
                    "source_frame": DEFAULT_BRIDGE_FRAME,
                    "target_frame": args.target_frame,
                    "error": f"{exc.__class__.__name__}: {exc}",
                }

        report: Dict[str, Any] = {
            "program": PROGRAM,
            "stage": 203,
            "mode": "probe",
            "created_at_utc": datetime.utcnow().isoformat(timespec="microseconds") + "Z",
            "safety_boundary": (
                "READ_ONLY_CAMERA_AND_TF_QUERY; NO_ROBOT_ARM_O10_BASE_HEAD_MOTION"
            ),
            "gdk_target_version": GDK_TARGET_VERSION,
            "gdk_runtime": runtime_diagnostics(module_file),
            "sdk_evidence": {
                "camera_intrinsic_api": "Camera.get_camera_intrinsic(CameraType)",
                "sensor_extrinsic_api": "TF.get_tf_from_sensor(SensorExtrinsicType)",
                "live_tf_api": "TF.lookup_transform[_latest](target, source)",
                "primary_enum": HEAD_RGBD_EXTRINSIC_ENUM,
                "bridge_frame": DEFAULT_BRIDGE_FRAME,
            },
            "camera_intrinsics": {
                "kHeadDepth": camera_intrinsic_report(camera, agibot_gdk, "kHeadDepth"),
                "kHeadColor": camera_intrinsic_report(camera, agibot_gdk, "kHeadColor"),
            },
            "live_tf": {
                "frame_count": len(frame_names),
                "all_frames": frame_names,
                "related_frames": related_tf_frames(frame_names),
                "bridge_to_target_latest": bridge_latest,
            },
            "sensor_extrinsics": extrinsic_results,
            "resolution": asdict(chain),
            "decision": {
                "candidate_chain": (
                    "kHeadDepth optical candidate -> "
                    f"SensorExtrinsicType.{HEAD_RGBD_EXTRINSIC_ENUM} -> "
                    f"{DEFAULT_BRIDGE_FRAME} -> live TF -> {args.target_frame}"
                ),
                "conversion_ready": chain.conversion_ready,
                "accepted_for_live": chain.accepted_for_live,
                "authoritative_base_xyz": False,
                "required_next_validation": (
                    "Place a measured target at a known location and verify axis signs, scale, "
                    "and base_link XYZ before enabling downstream motion."
                ),
            },
        }
        report_path = write_probe_report(report, args.probe_report)
        print(json.dumps(report, ensure_ascii=False, separators=(",", ":")), flush=True)
        LOGGER.info("Calibration probe report=%s", report_path)
        LOGGER.info(
            "Resolution status=%s; conversion_ready=%s; accepted_for_live=%s",
            chain.status,
            chain.conversion_ready,
            chain.accepted_for_live,
        )
        return 0 if chain.conversion_ready else 3
    finally:
        if camera is not None:
            try:
                camera.close_camera()
            except Exception as exc:
                LOGGER.warning("Camera cleanup failed: %s", exc)
        tf = None
        if initialized:
            try:
                release_result = agibot_gdk.gdk_release()
                if release_result != agibot_gdk.GDKRes.kSuccess:
                    LOGGER.warning("GDK release returned: %r", release_result)
            except Exception as exc:
                LOGGER.warning("GDK cleanup failed: %s", exc)


def process_pair(
    args: argparse.Namespace,
    model: Any,
    class_id: int,
    color_image: Any,
    depth_image: Any,
    intrinsics: Tuple[float, float, float, float],
) -> Tuple[TrayDepthXYZ202, np.ndarray, Optional[np.ndarray], float]:
    color = decode_gdk_color(color_image)
    rgb_timestamp_ns = int(getattr(color_image, "timestamp_ns", 0)) or time.time_ns()
    detection = detect_tray(model, color, class_id, args.confidence, args.device)
    rgb_size = (color.shape[1], color.shape[0])
    if not detection.detected or detection.center_pixel is None:
        return empty_result(detection, rgb_size, rgb_timestamp_ns, detection.reject_reason or "no_detection", intrinsics=intrinsics), color, None, 1.0
    if depth_image is None:
        return empty_result(detection, rgb_size, rgb_timestamp_ns, "no_nearest_depth_image", intrinsics=intrinsics), color, None, 1.0
    depth_timestamp_ns = int(getattr(depth_image, "timestamp_ns", 0))
    sync_delta_ms = abs(depth_timestamp_ns - rgb_timestamp_ns) / 1_000_000.0 if depth_timestamp_ns > 0 else None
    depth, color_format, bit_depth = decode_gdk_depth(depth_image)
    depth_size = (depth.shape[1], depth.shape[0])
    scale_to_m, unit_source = resolve_depth_scale(depth, color_format, bit_depth, args.depth_unit)
    center_depth = rgb_to_depth_pixel(detection.center_pixel, color.shape, depth.shape)
    if sync_delta_ms is None or sync_delta_ms > args.max_sync_ms:
        return empty_result(detection, rgb_size, rgb_timestamp_ns, "rgb_depth_sync_delta_exceeded", depth_size, depth_timestamp_ns or None, sync_delta_ms, intrinsics, center_depth=center_depth), color, depth, scale_to_m
    stats, valid, reason = sample_depth(depth, center_depth[0], center_depth[1], args.depth_radius, scale_to_m, unit_source, args.min_depth_m, args.max_depth_m, args.min_valid_pixels, args.min_valid_ratio)
    if not valid or stats.median_m is None:
        return empty_result(detection, rgb_size, rgb_timestamp_ns, reason or "invalid_depth", depth_size, depth_timestamp_ns, sync_delta_ms, intrinsics, stats, center_depth), color, depth, scale_to_m
    camera_xyz = deproject(center_depth[0], center_depth[1], stats.median_m, intrinsics)
    result = TrayDepthXYZ202(
        stage=202, detected=True, depth_valid=True,
        camera_x=camera_xyz[0], camera_y=camera_xyz[1], camera_z=camera_xyz[2],
        confidence=detection.confidence, bbox_rgb=detection.bbox, center_rgb=detection.center_pixel,
        center_depth=center_depth, rgb_size=rgb_size, depth_size=depth_size,
        rgb_timestamp_ns=rgb_timestamp_ns, depth_timestamp_ns=depth_timestamp_ns,
        sync_delta_ms=sync_delta_ms, frame_timestamp=rgb_timestamp_ns/1_000_000_000.0,
        frame_timestamp_ns=rgb_timestamp_ns, intrinsics=intrinsics, depth_statistics=stats,
        alignment_mode="scaled_rgb_pixel_to_nearest_head_depth",
        source_frame="kHeadDepth", reject_reason=None,
    )
    return result, color, depth, scale_to_m



def get_camera_calibration(
    camera: Any,
    agibot_gdk: Any,
    camera_type_name: str,
) -> Tuple[Tuple[float, float, float, float], Tuple[float, ...]]:
    """Read and validate one GDK camera intrinsic/distortion record."""

    camera_type = getattr(agibot_gdk.CameraType, camera_type_name, None)
    if camera_type is None:
        raise RuntimeError(f"CameraType.{camera_type_name} is absent")
    record = camera.get_camera_intrinsic(camera_type)
    intrinsics = tuple(float(value) for value in list(record.intrinsic)[:4])
    distortion = tuple(float(value) for value in list(record.distortion))
    if len(intrinsics) != 4 or not all(math.isfinite(value) for value in intrinsics):
        raise RuntimeError(f"Invalid {camera_type_name} intrinsics: {intrinsics!r}")
    if intrinsics[0] <= 0 or intrinsics[1] <= 0:
        raise RuntimeError(f"Invalid {camera_type_name} focal lengths: {intrinsics!r}")
    if not all(math.isfinite(value) for value in distortion):
        raise RuntimeError(f"Invalid {camera_type_name} distortion: {distortion!r}")
    return intrinsics, distortion


def quaternion_rotation_matrix(rotation_xyzw: Sequence[float]) -> np.ndarray:
    """Return the 3x3 rotation matrix used by apply_transform."""

    qx, qy, qz, qw = _finite_tuple(rotation_xyzw, 4, "rotation quaternion")
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm < 1e-9:
        raise ValueError("rotation quaternion has zero norm")
    qx, qy, qz, qw = (qx / norm, qy / norm, qz / norm, qw / norm)
    return np.asarray(
        [
            [1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qz * qw), 2.0 * (qx * qz + qy * qw)],
            [2.0 * (qx * qy + qz * qw), 1.0 - 2.0 * (qx * qx + qz * qz), 2.0 * (qy * qz - qx * qw)],
            [2.0 * (qx * qz - qy * qw), 2.0 * (qy * qz + qx * qw), 1.0 - 2.0 * (qx * qx + qy * qy)],
        ],
        dtype=np.float64,
    )


def find_registered_depth_candidate(
    depth: np.ndarray,
    scale_to_m: float,
    unit_source: str,
    center_rgb: Tuple[int, int],
    rgb_shape: Sequence[int],
    depth_intrinsics: Tuple[float, float, float, float],
    color_intrinsics: Tuple[float, float, float, float],
    color_distortion: Sequence[float],
    depth_to_color_translation: Tuple[float, float, float],
    depth_to_color_rotation_xyzw: Tuple[float, float, float, float],
    args: argparse.Namespace,
) -> Dict[str, Any]:
    """Find the HeadDepth pixel that reprojects nearest to the YOLO color center.

    This is a diagnostic alternative to proportional RGB-to-depth pixel scaling.
    It uses GDK's factory kHeadDepthToHeadColor transform and does not change the
    authoritative output contract.
    """

    rough_u, rough_v = rgb_to_depth_pixel(center_rgb, rgb_shape, depth.shape)
    radius = int(args.registration_search_radius_px)
    height, width = depth.shape
    x1, x2 = max(0, rough_u - radius), min(width, rough_u + radius + 1)
    y1, y2 = max(0, rough_v - radius), min(height, rough_v + radius + 1)
    roi = depth[y1:y2, x1:x2].astype(np.float64, copy=False)
    yy, xx = np.indices(roi.shape, dtype=np.float64)
    raw = roi.reshape(-1)
    uu = (xx.reshape(-1) + x1)
    vv = (yy.reshape(-1) + y1)
    meters = raw * float(scale_to_m)
    valid = (
        np.isfinite(meters)
        & (meters >= float(args.min_depth_m))
        & (meters <= float(args.max_depth_m))
    )
    if not np.any(valid):
        return {
            "valid": False,
            "reason": "registration_search_has_no_valid_depth",
            "rough_depth_pixel": [int(rough_u), int(rough_v)],
            "candidate_count": 0,
        }

    z = meters[valid]
    u = uu[valid]
    v = vv[valid]
    fx_d, fy_d, cx_d, cy_d = depth_intrinsics
    points_depth = np.column_stack(((u - cx_d) * z / fx_d, (v - cy_d) * z / fy_d, z))
    rotation = quaternion_rotation_matrix(depth_to_color_rotation_xyzw)
    translation = np.asarray(depth_to_color_translation, dtype=np.float64).reshape(1, 3)
    points_color = points_depth @ rotation.T + translation
    positive = np.isfinite(points_color).all(axis=1) & (points_color[:, 2] > 1e-6)
    if not np.any(positive):
        return {
            "valid": False,
            "reason": "registration_candidates_behind_color_camera",
            "rough_depth_pixel": [int(rough_u), int(rough_v)],
            "candidate_count": int(points_depth.shape[0]),
        }

    points_color = points_color[positive]
    u = u[positive]
    v = v[positive]
    camera_matrix = np.asarray(
        [
            [color_intrinsics[0], 0.0, color_intrinsics[2]],
            [0.0, color_intrinsics[1], color_intrinsics[3]],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )
    distortion = np.asarray(tuple(color_distortion), dtype=np.float64)
    projected, _jacobian = cv2.projectPoints(
        points_color.reshape(-1, 1, 3),
        np.zeros((3, 1), dtype=np.float64),
        np.zeros((3, 1), dtype=np.float64),
        camera_matrix,
        distortion,
    )
    projected = projected.reshape(-1, 2)
    target = np.asarray(center_rgb, dtype=np.float64).reshape(1, 2)
    errors = np.linalg.norm(projected - target, axis=1)
    minimum_error = float(np.min(errors))
    # Several surfaces can reproject to nearly the same color pixel.  Apply a
    # small reprojection tolerance, then use the nearest color-camera Z as a
    # z-buffer so the visible foreground surface wins over background depth.
    close_indices = np.flatnonzero(errors <= minimum_error + 0.25)
    best = int(close_indices[np.argmin(points_color[close_indices, 2])])
    selected_u = int(round(float(u[best])))
    selected_v = int(round(float(v[best])))
    residual = float(errors[best])
    stats, depth_valid, reason = sample_depth(
        depth,
        selected_u,
        selected_v,
        int(args.registration_patch_radius_px),
        scale_to_m,
        unit_source,
        args.min_depth_m,
        args.max_depth_m,
        args.min_valid_pixels,
        args.min_valid_ratio,
    )
    if residual > float(args.max_registration_residual_px):
        depth_valid = False
        reason = "registration_reprojection_residual_exceeded"
    camera_xyz = (
        deproject(selected_u, selected_v, float(stats.median_m), depth_intrinsics)
        if depth_valid and stats.median_m is not None
        else None
    )
    return {
        "valid": bool(depth_valid and camera_xyz is not None),
        "reason": reason,
        "rough_depth_pixel": [int(rough_u), int(rough_v)],
        "registered_depth_pixel": [selected_u, selected_v],
        "depth_pixel_delta_from_scaled": [selected_u - int(rough_u), selected_v - int(rough_v)],
        "candidate_count": int(points_color.shape[0]),
        "reprojection_residual_px": residual,
        "projected_color_pixel": [float(projected[best, 0]), float(projected[best, 1])],
        "depth_statistics": asdict(stats),
        "camera_xyz_m": list(camera_xyz) if camera_xyz is not None else None,
    }


class CoordinateDiagnosisSession:
    """Capture matched legacy and registered coordinate samples for A/B/C."""

    def __init__(self, expected_distance_mm: float, minimum: int, window: int) -> None:
        self.expected_distance_mm = float(expected_distance_mm)
        self.minimum = int(minimum)
        self.window = int(window)
        self.started_at_utc = utc_now_iso()
        self.ended_at_utc: Optional[str] = None
        self.stop_reason: Optional[str] = None
        self.last_marked_phase: Optional[str] = None
        self.stability_gate = ContinuousStabilityGate(self.window)
        self.recent = self.stability_gate.samples
        self.samples: Dict[str, List[Dict[str, Any]]] = {phase: [] for phase in VALIDATION_PHASES}
        self.marks: List[Dict[str, Any]] = []
        self.phase_lock_rejections: List[Dict[str, Any]] = []
        self.valid_since_mark = 0
        self.invalid_since_mark = 0

    def record(self, sample: Optional[Dict[str, Any]]) -> bool:
        if sample is None:
            self.invalid_since_mark += 1
            self.stability_gate.record(None, "invalid_or_unmatched_depth_tf_frame")
            return False
        required = (
            "legacy_camera_xyz_m", "legacy_base_xyz_m",
            "registered_camera_xyz_m", "registered_base_xyz_m",
        )
        if any(sample.get(key) is None for key in required):
            self.invalid_since_mark += 1
            return False
        self.stability_gate.record(sample)
        self.valid_since_mark += 1
        return True

    def activate(self, phase: str) -> Tuple[bool, str]:
        selected = phase.upper()
        expected_index = 0 if self.last_marked_phase is None else VALIDATION_PHASES.index(self.last_marked_phase) + 1
        expected = VALIDATION_PHASES[expected_index] if expected_index < len(VALIDATION_PHASES) else "Q"
        if selected != expected:
            return False, f"out-of-order phase {selected}; expected {expected}"
        captured, stability = self.stability_gate.stable_snapshot()
        if captured is None:
            self.phase_lock_rejections.append({
                "phase": selected,
                "attempted_at_utc": utc_now_iso(),
                "result": "PHASE_NOT_STABLE",
                "assessment": stability,
            })
            reason_codes = [reason["code"] for reason in stability["reasons"]]
            return False, f"PHASE_NOT_STABLE phase {selected}: {reason_codes}"
        self.samples[selected] = captured
        self.marks.append({
            "phase": selected,
            "marked_at_utc": utc_now_iso(),
            "captured_samples": len(captured),
            "valid_frames_since_previous_mark": self.valid_since_mark,
            "invalid_frames_since_previous_mark": self.invalid_since_mark,
            "first_frame_timestamp_ns": captured[0]["frame_timestamp_ns"],
            "last_frame_timestamp_ns": captured[-1]["frame_timestamp_ns"],
            "sampling_time_window": stability["time_window"],
            "stability_assessment": stability,
        })
        self.last_marked_phase = selected
        self.stability_gate.reset("phase_locked", {"phase": selected})
        self.valid_since_mark = 0
        self.invalid_since_mark = 0
        return True, f"phase {selected} saved from {len(captured)} matched samples"

    def display_state(self) -> Dict[str, Any]:
        index = 0 if self.last_marked_phase is None else VALIDATION_PHASES.index(self.last_marked_phase) + 1
        stability = self.stability_gate.assessment()
        return {
            "last_marked_phase": self.last_marked_phase,
            "next_phase": VALIDATION_PHASES[index] if index < len(VALIDATION_PHASES) else None,
            "ready_samples": len(self.recent),
            "window_samples": self.window,
            "stable_status": stability["status"],
            "stable_reasons": [reason["code"] for reason in stability["reasons"]],
            "counts": {phase: len(self.samples[phase]) for phase in VALIDATION_PHASES},
        }

    def finish(self, reason: str) -> None:
        if self.ended_at_utc is None:
            self.ended_at_utc = utc_now_iso()
            self.stop_reason = reason

    def _phase_report(self, phase: str) -> Dict[str, Any]:
        samples = self.samples[phase]
        mark = next((item for item in self.marks if item["phase"] == phase), None)
        def vectors(name: str, labels: Sequence[str]) -> Optional[Dict[str, Any]]:
            return vector_statistics([sample[name] for sample in samples], labels)
        return {
            "marked": mark is not None,
            "accepted_matched_samples": len(samples),
            "meets_minimum_samples": len(samples) >= self.minimum,
            "mark": mark,
            "sampling_time_window": mark.get("sampling_time_window") if mark else None,
            "stability_assessment_at_lock": mark.get("stability_assessment") if mark else None,
            "statistics": {
                "confidence": scalar_statistics([sample["confidence"] for sample in samples]),
                "center_rgb_px": vectors("center_rgb_px", ("u", "v")),
                "scaled_depth_pixel": vectors("legacy_depth_pixel", ("u", "v")),
                "registered_depth_pixel": vectors("registered_depth_pixel", ("u", "v")),
                "depth_pixel_delta_registered_minus_scaled": vectors("depth_pixel_delta", ("du", "dv")),
                "registration_residual_px": scalar_statistics([sample["registration_residual_px"] for sample in samples]),
                "legacy_depth_m": scalar_statistics([sample["legacy_depth_m"] for sample in samples]),
                "registered_depth_m": scalar_statistics([sample["registered_depth_m"] for sample in samples]),
                "legacy_depth_valid_ratio": scalar_statistics([sample["legacy_depth_valid_ratio"] for sample in samples]),
                "legacy_depth_mad_m": scalar_statistics([sample["legacy_depth_mad_m"] for sample in samples if sample["legacy_depth_mad_m"] is not None]),
                "registered_depth_valid_ratio": scalar_statistics([sample["registered_depth_valid_ratio"] for sample in samples]),
                "registered_depth_mad_m": scalar_statistics([sample["registered_depth_mad_m"] for sample in samples if sample["registered_depth_mad_m"] is not None]),
                "legacy_camera_xyz_m": vectors("legacy_camera_xyz_m", ("x", "y", "z")),
                "registered_camera_xyz_m": vectors("registered_camera_xyz_m", ("x", "y", "z")),
                "legacy_base_xyz_m": vectors("legacy_base_xyz_m", ("x", "y", "z")),
                "registered_base_xyz_m": vectors("registered_base_xyz_m", ("x", "y", "z")),
                "sync_delta_ms": scalar_statistics([sample["sync_delta_ms"] for sample in samples if sample["sync_delta_ms"] is not None]),
                "tf_age_ms": scalar_statistics([sample["tf_age_ms"] for sample in samples if sample["tf_age_ms"] is not None]),
                "bridge_tf_translation_m": vectors("bridge_tf_translation_m", ("x", "y", "z")),
                "bridge_tf_rotation_xyzw": vectors("bridge_tf_rotation_xyzw", ("x", "y", "z", "w")),
                "composed_tf_translation_m": vectors("composed_tf_translation_m", ("x", "y", "z")),
            },
        }

    def _displacement(self, start: str, end: str, method: str, expected_motion: str) -> Dict[str, Any]:
        a = self._phase_report(start)["statistics"]
        b = self._phase_report(end)["statistics"]
        camera_key = f"{method}_camera_xyz_m"
        base_key = f"{method}_base_xyz_m"
        if a.get(camera_key) is None or b.get(camera_key) is None:
            return {"available": False, "reason": "missing phase samples"}
        camera = subtract_vectors(b[camera_key]["mean"], a[camera_key]["mean"])
        base = subtract_vectors(b[base_key]["mean"], a[base_key]["mean"])
        camera_magnitude = vector_magnitude(camera)
        base_magnitude = vector_magnitude(base)
        return {
            "available": True,
            "method": method,
            "from_phase": start,
            "to_phase": end,
            "expected_motion": expected_motion,
            "camera_vector_mm": [value * 1000.0 for value in camera],
            "base_vector_mm": [value * 1000.0 for value in base],
            "camera_magnitude_mm": camera_magnitude * 1000.0,
            "base_magnitude_mm": base_magnitude * 1000.0,
            "rigid_transform_magnitude_delta_mm": abs(camera_magnitude - base_magnitude) * 1000.0,
            "camera_scale_error": distance_error(camera_magnitude, self.expected_distance_mm),
            "base_scale_error": distance_error(base_magnitude, self.expected_distance_mm),
        }

    def build_report(
        self,
        args: argparse.Namespace,
        module_file: Optional[Path],
        chain: Optional[CalibrationChain],
        model_path: Path,
        depth_intrinsics: Optional[Tuple[float, float, float, float]],
        color_intrinsics: Optional[Tuple[float, float, float, float]],
        color_distortion: Optional[Tuple[float, ...]],
        depth_to_color: Optional[Dict[str, Any]],
    ) -> Dict[str, Any]:
        phases = {phase: self._phase_report(phase) for phase in VALIDATION_PHASES}
        complete = all(phases[phase]["meets_minimum_samples"] for phase in VALIDATION_PHASES)
        distance = f"{self.expected_distance_mm:g} mm"
        comparisons: Dict[str, Any] = {}
        for label, start, end, motion in (
            ("A_to_B", "A", "B", f"{distance} toward image bottom"),
            ("B_to_C", "B", "C", f"{distance} toward image left"),
        ):
            comparisons[label] = {
                "legacy_scaled_pixel": self._displacement(start, end, "legacy", motion),
                "registered_depth_to_color": self._displacement(start, end, "registered", motion),
            }
        evidence: List[str] = []
        for label, comparison in comparisons.items():
            for method, result in comparison.items():
                if result.get("available"):
                    delta = result["rigid_transform_magnitude_delta_mm"]
                    if delta <= 1e-3:
                        evidence.append(
                            f"{label}/{method}: camera and base displacement magnitudes agree within {delta:.6f} mm; rigid TF is not the source of scale change."
                        )
        return {
            "program": PROGRAM,
            "stage": 203,
            "mode": "coordinate_chain_diagnosis",
            "created_at_utc": utc_now_iso(),
            "session_started_at_utc": self.started_at_utc,
            "session_ended_at_utc": self.ended_at_utc,
            "stop_reason": self.stop_reason,
            "status": "COMPLETE" if complete else "INCOMPLETE",
            "diagnosis_only": True,
            "authoritative_base_xyz": False,
            "safety_boundary": "READ_ONLY_CAMERA_AND_TF_QUERY; NO_ROBOT_ARM_O10_BASE_HEAD_MOTION",
            "gdk_target_version": GDK_TARGET_VERSION,
            "gdk_runtime": runtime_diagnostics(module_file),
            "head_pitch_joint_function": HEAD_PITCH_JOINT_FUNCTION,
            "head_angle_prerequisite_deg": HEAD_ANGLE_PREREQUISITE_DEG,
            "model_path": str(model_path),
            "instructions": {
                "A": "Do not touch the tray. Wait until the window shows STABLE_READY, then press A.",
                "B": f"Move {distance} toward image bottom, release the tray completely, wait for STABLE_READY, then press B.",
                "C": f"Move {distance} toward image left, release the tray completely, wait for STABLE_READY, then press C.",
                "stop": "Press Q or ESC after C.",
            },
            "configuration": {
                "expected_distance_mm": self.expected_distance_mm,
                "minimum_matched_samples": self.minimum,
                "phase_window_samples": self.window,
                "registration_search_radius_px": args.registration_search_radius_px,
                "registration_patch_radius_px": args.registration_patch_radius_px,
                "max_registration_residual_px": args.max_registration_residual_px,
                "confidence_threshold": args.confidence,
                "tf_query_mode": args.tf_query_mode,
                "target_frame": args.target_frame,
                "continuous_stability_gate": self.stability_gate.configuration,
            },
            "calibration_chain": asdict(chain) if chain else None,
            "depth_intrinsics_fx_fy_cx_cy": depth_intrinsics,
            "color_intrinsics_fx_fy_cx_cy": color_intrinsics,
            "color_distortion": color_distortion,
            "depth_to_color_factory_extrinsic": depth_to_color,
            "phase_marks": self.marks,
            "phase_lock_rejections": self.phase_lock_rejections,
            "stability_reset_events": self.stability_gate.reset_events,
            "phases": phases,
            "method_comparison": comparisons,
            "diagnostic_evidence": evidence,
            "interpretation_notes": [
                "legacy_scaled_pixel reproduces v2 proportional RGB-to-depth pixel scaling.",
                "registered_depth_to_color searches HeadDepth points and reprojects them with kHeadDepthToHeadColor into HeadColor.",
                "A rigid transform preserves displacement magnitude; matching camera/base magnitudes localize scale error upstream of Camera-to-Base TF.",
                "A/B/C can lock only when the entire contiguous window is STABLE_READY; movement and invalid frames are excluded.",
                "PHASE_NOT_STABLE attempts are retained in phase_lock_rejections and never become phase data.",
                "This report is diagnostic evidence only and cannot authorize robot motion or mark base XYZ authoritative.",
            ],
        }


def default_diagnosis_report_path() -> Path:
    stamp = datetime.utcnow().strftime("%Y%m%d_%H%M%S_%f")
    return Path(__file__).resolve().parent / "reports" / f"203_coordinate_chain_diagnosis_{stamp}.json"


def write_diagnosis_report(report: Mapping[str, Any], requested: Optional[Path]) -> Path:
    path = requested.expanduser().resolve() if requested else default_diagnosis_report_path()
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + ".tmp")
    temporary.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    temporary.replace(path)
    return path


def run_coordinate_diagnosis(args: argparse.Namespace, model: Any, class_id: int) -> int:
    """Compare legacy and factory-extrinsic RGB/depth alignment, read-only."""

    agibot_gdk, module_file = import_current_gdk()
    initialized = False
    camera = None
    tf = None
    chain: Optional[CalibrationChain] = None
    depth_intrinsics: Optional[Tuple[float, float, float, float]] = None
    color_intrinsics: Optional[Tuple[float, float, float, float]] = None
    color_distortion: Optional[Tuple[float, ...]] = None
    depth_to_color_report: Optional[Dict[str, Any]] = None
    depth_to_color_translation: Optional[Tuple[float, float, float]] = None
    depth_to_color_rotation: Optional[Tuple[float, float, float, float]] = None
    last_rgb_timestamp: Optional[int] = None
    processed = 0
    stop_reason = "unknown"
    model_path = resolve_model_path(args.model)
    session = CoordinateDiagnosisSession(
        args.expected_distance_mm,
        args.min_phase_samples,
        args.phase_window_samples,
    )
    try:
        init_result = agibot_gdk.gdk_init()
        if init_result != agibot_gdk.GDKRes.kSuccess:
            raise RuntimeError(f"GDK initialization failed: {init_result!r}")
        initialized = True
        camera = agibot_gdk.Camera([agibot_gdk.CameraType.kHeadColor, agibot_gdk.CameraType.kHeadDepth])
        tf = agibot_gdk.TF()
        time.sleep(args.init_wait)
        depth_intrinsics, _depth_distortion = get_camera_calibration(camera, agibot_gdk, "kHeadDepth")
        color_intrinsics, color_distortion = get_camera_calibration(camera, agibot_gdk, "kHeadColor")
        _raw, depth_to_color_translation, depth_to_color_rotation, depth_to_color_norm = get_sensor_extrinsic(
            tf, agibot_gdk, HEAD_DEPTH_TO_COLOR_ENUM
        )
        depth_to_color_report = {
            "enum": HEAD_DEPTH_TO_COLOR_ENUM,
            "translation_m": depth_to_color_translation,
            "rotation_xyzw": depth_to_color_rotation,
            "raw_quaternion_norm": depth_to_color_norm,
            "direction_used": "HeadDepth_to_HeadColor",
        }
        chain = resolve_calibration_chain(tf, agibot_gdk, args.target_frame, True)
        if not chain.conversion_ready or chain.sensor_translation is None or chain.sensor_rotation_xyzw is None:
            raise RuntimeError(f"Calibration chain incomplete: {chain.status}; {chain.warnings!r}")
        LOGGER.info(
            "Coordinate diagnosis compares scaled RGB pixel versus %s reprojection; expected moves=%.1f mm; safety=READ_ONLY",
            HEAD_DEPTH_TO_COLOR_ENUM,
            args.expected_distance_mm,
        )
        LOGGER.info(
            "Stable phase sampling: move -> release tray completely -> wait STABLE_READY -> "
            "press A/B/C. PHASE_NOT_STABLE never records a phase or a movement window."
        )
        if args.display:
            flags = cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO | getattr(cv2, "WINDOW_GUI_NORMAL", 0)
            cv2.namedWindow(args.window_name, flags)
            cv2.resizeWindow(args.window_name, args.window_width, args.window_height)
            cv2.moveWindow(args.window_name, 20, 20)

        while not _STOP_REQUESTED:
            color_image = camera.get_latest_image(agibot_gdk.CameraType.kHeadColor, float(args.camera_timeout_ms))
            if color_image is None:
                time.sleep(args.retry_delay)
                continue
            rgb_timestamp = int(getattr(color_image, "timestamp_ns", 0))
            if rgb_timestamp and rgb_timestamp == last_rgb_timestamp:
                time.sleep(args.retry_delay)
                continue
            last_rgb_timestamp = rgb_timestamp
            depth_image = camera.get_nearest_image(
                agibot_gdk.CameraType.kHeadDepth,
                rgb_timestamp,
                float(args.camera_timeout_ms),
            )
            legacy_depth, color, depth, scale_to_m = process_pair(
                args, model, class_id, color_image, depth_image, depth_intrinsics
            )
            registered: Optional[Dict[str, Any]] = None
            unit_source = (
                legacy_depth.depth_statistics.unit_source
                if legacy_depth.depth_statistics is not None
                else "diagnostic_recomputed"
            )
            if (
                depth is not None
                and legacy_depth.center_rgb is not None
                and legacy_depth.sync_delta_ms is not None
                and legacy_depth.sync_delta_ms <= args.max_sync_ms
                and depth_to_color_translation is not None
                and depth_to_color_rotation is not None
                and color_intrinsics is not None
                and color_distortion is not None
            ):
                registered = find_registered_depth_candidate(
                    depth,
                    scale_to_m,
                    unit_source,
                    legacy_depth.center_rgb,
                    color.shape,
                    depth_intrinsics,
                    color_intrinsics,
                    color_distortion,
                    depth_to_color_translation,
                    depth_to_color_rotation,
                    args,
                )

            bridge_snapshot: Optional[TransformSnapshot] = None
            composed_translation: Optional[Tuple[float, float, float]] = None
            composed_rotation: Optional[Tuple[float, float, float, float]] = None
            try:
                bridge_snapshot = query_transform_snapshot(
                    tf,
                    chain.bridge_frame,
                    chain.target_frame,
                    legacy_depth.frame_timestamp_ns,
                    args.tf_query_mode,
                    args.max_tf_age_ms,
                )
                composed_translation, composed_rotation = compose_transform_components(
                    bridge_snapshot.translation,
                    bridge_snapshot.rotation_xyzw,
                    chain.sensor_translation,
                    chain.sensor_rotation_xyzw,
                )
            except Exception as exc:
                LOGGER.warning("Diagnostic TF rejected: %s: %s", exc.__class__.__name__, exc)

            legacy_base: Optional[Tuple[float, float, float]] = None
            registered_base: Optional[Tuple[float, float, float]] = None
            if (
                composed_translation is not None
                and composed_rotation is not None
                and legacy_depth.depth_valid
                and legacy_depth.camera_x is not None
                and legacy_depth.camera_y is not None
                and legacy_depth.camera_z is not None
            ):
                legacy_base = apply_transform(
                    (legacy_depth.camera_x, legacy_depth.camera_y, legacy_depth.camera_z),
                    composed_translation,
                    composed_rotation,
                )
            registered_camera = registered.get("camera_xyz_m") if registered and registered.get("valid") else None
            if composed_translation is not None and composed_rotation is not None and registered_camera is not None:
                registered_base = apply_transform(tuple(registered_camera), composed_translation, composed_rotation)

            legacy_result = build_stage203_result(
                legacy_depth,
                chain,
                args.tf_query_mode,
                snapshot=(
                    TransformSnapshot(
                        source_frame=chain.camera_data_frame,
                        target_frame=chain.target_frame,
                        query_mode=args.tf_query_mode,
                        timestamp_ns=bridge_snapshot.timestamp_ns,
                        age_ms=bridge_snapshot.age_ms,
                        translation=composed_translation,
                        rotation_xyzw=composed_rotation,
                        quaternion_norm=1.0,
                    )
                    if bridge_snapshot is not None and composed_translation is not None and composed_rotation is not None
                    else None
                ),
                bridge_snapshot=bridge_snapshot,
                base_xyz=legacy_base,
                reject_reason=None if legacy_base is not None else (legacy_depth.reject_reason or "legacy_or_tf_invalid"),
            )

            sample: Optional[Dict[str, Any]] = None
            legacy_depth_m = legacy_depth.depth_statistics.median_m if legacy_depth.depth_statistics else None
            registered_stats = registered.get("depth_statistics") if registered else None
            registered_depth_m = registered_stats.get("median_m") if registered_stats else None
            if (
                legacy_base is not None
                and registered_base is not None
                and legacy_depth.center_rgb is not None
                and legacy_depth.center_depth is not None
                and legacy_depth.confidence is not None
                and legacy_depth_m is not None
                and registered is not None
                and registered.get("registered_depth_pixel") is not None
                and registered_camera is not None
                and registered_depth_m is not None
            ):
                sample = {
                    "frame_timestamp_ns": legacy_depth.frame_timestamp_ns,
                    "confidence": float(legacy_depth.confidence),
                    "center_rgb_px": [float(value) for value in legacy_depth.center_rgb],
                    "legacy_depth_pixel": [float(value) for value in legacy_depth.center_depth],
                    "registered_depth_pixel": [float(value) for value in registered["registered_depth_pixel"]],
                    "depth_pixel_delta": [float(value) for value in registered["depth_pixel_delta_from_scaled"]],
                    "registration_residual_px": float(registered["reprojection_residual_px"]),
                    "legacy_depth_m": float(legacy_depth_m),
                    "registered_depth_m": float(registered_depth_m),
                    # The stable gate uses the factory-registered path as its primary metric.
                    "depth_m": float(registered_depth_m),
                    "legacy_depth_valid_ratio": float(legacy_depth.depth_statistics.valid_ratio),
                    "legacy_depth_mad_m": legacy_depth.depth_statistics.mad_m,
                    "registered_depth_valid_ratio": float(registered_stats["valid_ratio"]),
                    "registered_depth_mad_m": registered_stats.get("mad_m"),
                    "legacy_camera_xyz_m": [legacy_depth.camera_x, legacy_depth.camera_y, legacy_depth.camera_z],
                    "registered_camera_xyz_m": [float(value) for value in registered_camera],
                    "camera_xyz_m": [float(value) for value in registered_camera],
                    "legacy_base_xyz_m": list(legacy_base),
                    "registered_base_xyz_m": list(registered_base),
                    "base_xyz_m": list(registered_base),
                    "sync_delta_ms": legacy_depth.sync_delta_ms,
                    "tf_age_ms": bridge_snapshot.age_ms if bridge_snapshot else None,
                    "bridge_tf_translation_m": list(bridge_snapshot.translation),
                    "bridge_tf_rotation_xyzw": list(bridge_snapshot.rotation_xyzw),
                    "composed_tf_translation_m": list(composed_translation),
                }
            session.record(sample)
            frame_evidence = {
                "stage": 203,
                "mode": "coordinate_chain_diagnosis",
                "frame_timestamp_ns": legacy_depth.frame_timestamp_ns,
                "matched_sample": sample is not None,
                "center_rgb": legacy_depth.center_rgb,
                "legacy_scaled_depth_pixel": legacy_depth.center_depth,
                "legacy_camera_xyz_m": [legacy_depth.camera_x, legacy_depth.camera_y, legacy_depth.camera_z],
                "legacy_base_xyz_m": legacy_base,
                "registered_candidate": registered,
                "registered_base_xyz_m": registered_base,
            }
            print(json.dumps(frame_evidence, ensure_ascii=False, separators=(",", ":")), flush=True)
            processed += 1
            if args.display:
                dashboard = render_dashboard203(
                    color,
                    depth,
                    legacy_result,
                    scale_to_m,
                    args.window_width,
                    args.window_height,
                    session.display_state(),
                )
                cv2.rectangle(dashboard, (8, 8), (1040, 64), (20, 24, 30), -1)
                status = "MATCHED" if sample is not None else "WAITING FOR BOTH METHODS"
                registered_px = registered.get("registered_depth_pixel") if registered else None
                residual = registered.get("reprojection_residual_px") if registered else None
                cv2.putText(dashboard, f"COORDINATE DIAGNOSIS | {status}", (20, 31), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (90, 225, 255), 2, cv2.LINE_AA)
                cv2.putText(dashboard, f"scaled_depth={legacy_depth.center_depth} registered_depth={registered_px} residual_px={residual}", (20, 55), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (230, 235, 240), 1, cv2.LINE_AA)
                cv2.imshow(args.window_name, dashboard)
                key = cv2.waitKey(1) & 0xFF
                if key in (ord("a"), ord("A"), ord("b"), ord("B"), ord("c"), ord("C")):
                    accepted, message = session.activate(chr(key).upper())
                    (LOGGER.info if accepted else LOGGER.warning)("Diagnosis marker: %s", message)
                elif key in (27, ord("q"), ord("Q")):
                    stop_reason = "operator_q_or_escape"
                    break
            if args.max_frames > 0 and processed >= args.max_frames:
                stop_reason = "max_frames_reached"
                break
        if _STOP_REQUESTED:
            stop_reason = "signal_stop_requested"
        elif stop_reason == "unknown":
            stop_reason = "diagnostic_loop_completed"
        return 0
    except Exception:
        stop_reason = "exception"
        raise
    finally:
        session.finish(stop_reason)
        try:
            report = session.build_report(
                args,
                module_file,
                chain,
                model_path,
                depth_intrinsics,
                color_intrinsics,
                color_distortion,
                depth_to_color_report,
            )
            report_path = write_diagnosis_report(report, args.diagnosis_report)
            size = report_path.stat().st_size
            LOGGER.info(
                "Coordinate diagnosis report=%s; status=%s; bytes=%d; phase_counts=%s",
                report_path,
                report["status"],
                size,
                {phase: len(session.samples[phase]) for phase in VALIDATION_PHASES},
            )
        except Exception as exc:
            LOGGER.exception("Unable to write coordinate diagnosis report: %s", exc)
        if camera is not None:
            try:
                camera.close_camera()
            except Exception as exc:
                LOGGER.warning("Camera cleanup failed: %s", exc)
        tf = None
        if initialized:
            try:
                release_result = agibot_gdk.gdk_release()
                if release_result != agibot_gdk.GDKRes.kSuccess:
                    LOGGER.warning("GDK release returned: %r", release_result)
            except Exception as exc:
                LOGGER.warning("GDK cleanup failed: %s", exc)

def run_live(args: argparse.Namespace, model: Any, class_id: int) -> int:
    agibot_gdk, module_file = import_current_gdk()
    LOGGER.info("GDK runtime=%s", json.dumps(runtime_diagnostics(module_file), ensure_ascii=False))
    initialized = False
    camera = None
    tf = None
    processed = 0
    last_rgb_timestamp = None
    model_path = resolve_model_path(args.model)
    validation = PhysicalValidationSession(
        args.expected_distance_mm,
        args.min_phase_samples,
        args.phase_window_samples,
    )
    calibration_chain: Optional[CalibrationChain] = None
    stop_reason = "unknown"
    try:
        init_result = agibot_gdk.gdk_init()
        if init_result != agibot_gdk.GDKRes.kSuccess:
            raise RuntimeError(f"GDK initialization failed: {init_result!r}")
        initialized = True

        # Read-only objects only.  Do not add Robot or any control object here.
        camera = agibot_gdk.Camera(
            [agibot_gdk.CameraType.kHeadColor, agibot_gdk.CameraType.kHeadDepth]
        )
        tf = agibot_gdk.TF()
        time.sleep(args.init_wait)

        intrinsics = get_current_intrinsics(camera, agibot_gdk)
        calibration_chain = resolve_calibration_chain(
            tf,
            agibot_gdk,
            args.target_frame,
            args.accept_sdk_head_rgbd_frame,
        )
        if not calibration_chain.conversion_ready:
            raise RuntimeError(
                f"Calibration chain is incomplete: {calibration_chain.status}; "
                f"warnings={calibration_chain.warnings!r}"
            )
        if not calibration_chain.accepted_for_live:
            raise RuntimeError(
                "Live conversion is hard-blocked. Run default probe mode first, inspect its "
                "report, then use --mode live --accept-sdk-head-rgbd-frame only for a "
                "provisional physical calibration check."
            )
        LOGGER.info("Live kHeadDepth intrinsics fx=%.9f fy=%.9f cx=%.9f cy=%.9f", *intrinsics)
        LOGGER.info(
            "Calibration chain=%s -> SensorExtrinsicType.%s -> %s -> live TF -> %s; "
            "status=%s; query_mode=%s; related_frames=%s",
            calibration_chain.camera_data_frame,
            calibration_chain.sensor_extrinsic_type,
            calibration_chain.bridge_frame,
            calibration_chain.target_frame,
            calibration_chain.status,
            args.tf_query_mode,
            calibration_chain.related_live_frames,
        )
        LOGGER.info(
            "Safety boundary=READ_ONLY_CAMERA_AND_TF_QUERY; no Robot or motion objects created"
        )
        LOGGER.info(
            "Physical validation: do not press during motion. Move the tray, release it "
            "completely, wait until the dashboard shows STABLE_READY, then press A/B/C in "
            "order (B=%.1f mm image-bottom; C=%.1f mm image-left). PHASE_NOT_STABLE never "
            "records a phase. Press Q/ESC after C to save the JSON report.",
            args.expected_distance_mm,
            args.expected_distance_mm,
        )
        if not args.display:
            LOGGER.warning(
                "--no-display disables A/B/C/Q window-key capture; the automatic report will "
                "be written but no phases can be marked"
            )

        if args.display:
            flags = cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO | getattr(cv2, "WINDOW_GUI_NORMAL", 0)
            cv2.namedWindow(args.window_name, flags)
            cv2.resizeWindow(args.window_name, args.window_width, args.window_height)
            cv2.moveWindow(args.window_name, 20, 20)

        while not _STOP_REQUESTED:
            color_image = camera.get_latest_image(
                agibot_gdk.CameraType.kHeadColor, float(args.camera_timeout_ms)
            )
            if color_image is None:
                LOGGER.warning("No Head Color image received; retrying")
                time.sleep(args.retry_delay)
                continue
            rgb_timestamp = int(getattr(color_image, "timestamp_ns", 0))
            if rgb_timestamp and rgb_timestamp == last_rgb_timestamp:
                time.sleep(args.retry_delay)
                continue
            last_rgb_timestamp = rgb_timestamp
            depth_image = camera.get_nearest_image(
                agibot_gdk.CameraType.kHeadDepth,
                rgb_timestamp,
                float(args.camera_timeout_ms),
            )
            depth_result, color, depth, scale_to_m = process_pair(
                args, model, class_id, color_image, depth_image, intrinsics
            )

            if not depth_result.depth_valid:
                result = build_stage203_result(
                    depth_result,
                    calibration_chain,
                    args.tf_query_mode,
                    reject_reason=depth_result.reject_reason or "stage202_invalid",
                )
            else:
                try:
                    if (
                        depth_result.camera_x is None
                        or depth_result.camera_y is None
                        or depth_result.camera_z is None
                    ):
                        raise RuntimeError("camera_xyz_missing")
                    bridge_snapshot = query_transform_snapshot(
                        tf,
                        calibration_chain.bridge_frame,
                        calibration_chain.target_frame,
                        depth_result.frame_timestamp_ns,
                        args.tf_query_mode,
                        args.max_tf_age_ms,
                    )
                    if (
                        calibration_chain.sensor_translation is None
                        or calibration_chain.sensor_rotation_xyzw is None
                    ):
                        raise RuntimeError("resolved_sensor_extrinsic_missing")
                    composed_translation, composed_rotation = compose_transform_components(
                        bridge_snapshot.translation,
                        bridge_snapshot.rotation_xyzw,
                        calibration_chain.sensor_translation,
                        calibration_chain.sensor_rotation_xyzw,
                    )
                    snapshot = TransformSnapshot(
                        source_frame=calibration_chain.camera_data_frame,
                        target_frame=calibration_chain.target_frame,
                        query_mode=args.tf_query_mode,
                        timestamp_ns=bridge_snapshot.timestamp_ns,
                        age_ms=bridge_snapshot.age_ms,
                        translation=composed_translation,
                        rotation_xyzw=composed_rotation,
                        quaternion_norm=1.0,
                    )
                    base_xyz = apply_transform(
                        (depth_result.camera_x, depth_result.camera_y, depth_result.camera_z),
                        composed_translation,
                        composed_rotation,
                    )
                    result = build_stage203_result(
                        depth_result,
                        calibration_chain,
                        args.tf_query_mode,
                        snapshot=snapshot,
                        bridge_snapshot=bridge_snapshot,
                        base_xyz=base_xyz,
                    )
                except Exception as exc:
                    reason = f"tf_transform_failed:{exc.__class__.__name__}:{exc}"
                    LOGGER.warning("Frame rejected: %s", reason)
                    result = build_stage203_result(
                        depth_result,
                        calibration_chain,
                        args.tf_query_mode,
                        reject_reason=reason,
                    )

            print(result.to_json(), flush=True)
            processed += 1
            validation.record(result)
            if args.jsonl_handle is not None:
                args.jsonl_handle.write(result.to_json() + "\n")
            if args.display:
                dashboard = render_dashboard203(
                    color,
                    depth,
                    result,
                    scale_to_m,
                    args.window_width,
                    args.window_height,
                    validation.display_state(),
                )
                cv2.imshow(args.window_name, dashboard)
                key = cv2.waitKey(1) & 0xFF
                if key in (ord("a"), ord("A"), ord("b"), ord("B"), ord("c"), ord("C")):
                    selected_phase = chr(key).upper()
                    accepted, message = validation.activate(selected_phase)
                    if accepted:
                        LOGGER.info("Validation marker: %s", message)
                    else:
                        LOGGER.warning("Validation marker rejected: %s", message)
                elif key in (27, ord("q"), ord("Q")):
                    stop_reason = "operator_q_or_escape"
                    break
            if args.max_frames > 0 and processed >= args.max_frames:
                stop_reason = "max_frames_reached"
                break
        if _STOP_REQUESTED:
            stop_reason = "signal_stop_requested"
        elif stop_reason == "unknown":
            stop_reason = "live_loop_completed"
        return 0
    except Exception:
        stop_reason = "exception"
        raise
    finally:
        validation.finish(stop_reason)
        try:
            report = validation.build_report(
                args,
                module_file,
                calibration_chain,
                model_path,
            )
            report_path = write_validation_report(report, args.validation_report)
            LOGGER.info(
                "Physical validation report=%s; status=%s; accepted_counts=%s",
                report_path,
                report["status"],
                validation.phase_counts(),
            )
        except Exception as exc:
            LOGGER.exception("Unable to write physical validation report: %s", exc)
        if camera is not None:
            try:
                camera.close_camera()
            except Exception as exc:
                LOGGER.warning("Camera cleanup failed: %s", exc)
        # GDK TF has no close method in the 4.1.5 Python interface.
        tf = None
        if initialized:
            try:
                release_result = agibot_gdk.gdk_release()
                if release_result != agibot_gdk.GDKRes.kSuccess:
                    LOGGER.warning("GDK release returned: %r", release_result)
            except Exception as exc:
                LOGGER.warning("GDK cleanup failed: %s", exc)



def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "203 v3 direct-run calibration, physical validation, and coordinate diagnosis "
            "(read-only Camera + SDK sensor extrinsic + TF query; no motion)."
        )
    )
    parser.add_argument(
        "--mode",
        choices=("probe", "live", "diagnose"),
        default=None,
        help="Omit for the direct-run menu; CLI automation may choose probe/live/diagnose.",
    )
    parser.add_argument(
        "--accept-sdk-head-rgbd-frame",
        action="store_true",
        help="CLI-only explicit acceptance for provisional live/diagnose modes; menu selection supplies this acknowledgement.",
    )
    parser.add_argument("--probe-report", type=Path)
    parser.add_argument("--validation-report", type=Path)
    parser.add_argument("--diagnosis-report", type=Path)
    parser.add_argument("--model", help="Optional tray model override; defaults to the published 201 model.")
    parser.add_argument("--confidence", type=float, default=DEFAULT_CONFIDENCE)
    parser.add_argument("--device", help="Optional Ultralytics device, e.g. 0 or cpu.")
    parser.add_argument("--depth-radius", type=int, default=DEFAULT_DEPTH_RADIUS)
    parser.add_argument("--depth-unit", choices=("auto", "m", "mm"), default="auto")
    parser.add_argument("--min-depth-m", type=float, default=DEFAULT_MIN_DEPTH_M)
    parser.add_argument("--max-depth-m", type=float, default=DEFAULT_MAX_DEPTH_M)
    parser.add_argument("--min-valid-pixels", type=int, default=DEFAULT_MIN_VALID_PIXELS)
    parser.add_argument("--min-valid-ratio", type=float, default=DEFAULT_MIN_VALID_RATIO)
    parser.add_argument("--max-sync-ms", type=float, default=DEFAULT_MAX_SYNC_MS)
    parser.add_argument("--target-frame", default=DEFAULT_TARGET_FRAME)
    parser.add_argument("--tf-query-mode", choices=("frame", "latest"), default="frame")
    parser.add_argument("--max-tf-age-ms", type=float, default=DEFAULT_MAX_TF_AGE_MS)
    parser.add_argument("--camera-timeout-ms", type=float, default=DEFAULT_CAMERA_TIMEOUT_MS)
    parser.add_argument("--init-wait", type=float, default=DEFAULT_INIT_WAIT_S)
    parser.add_argument("--retry-delay", type=float, default=DEFAULT_RETRY_DELAY_S)
    parser.add_argument("--max-frames", type=int, default=0, help="0 means run until stopped.")
    parser.add_argument("--expected-distance-mm", type=float, default=DEFAULT_EXPECTED_DISTANCE_MM)
    parser.add_argument("--min-phase-samples", type=int, default=DEFAULT_MIN_PHASE_SAMPLES)
    parser.add_argument("--phase-window-samples", type=int, default=DEFAULT_PHASE_WINDOW_SAMPLES)
    parser.add_argument("--registration-search-radius-px", type=int, default=DEFAULT_REGISTRATION_SEARCH_RADIUS_PX)
    parser.add_argument("--registration-patch-radius-px", type=int, default=DEFAULT_REGISTRATION_PATCH_RADIUS_PX)
    parser.add_argument("--max-registration-residual-px", type=float, default=DEFAULT_MAX_REGISTRATION_RESIDUAL_PX)
    display = parser.add_mutually_exclusive_group()
    display.add_argument("--display", dest="display", action="store_true")
    display.add_argument("--no-display", dest="display", action="store_false")
    parser.set_defaults(display=True)
    parser.add_argument("--window-name", default="G2 Vision 203 v3 - Camera to Base Diagnosis")
    parser.add_argument("--window-width", type=int, default=DEFAULT_WINDOW_WIDTH)
    parser.add_argument("--window-height", type=int, default=DEFAULT_WINDOW_HEIGHT)
    parser.add_argument("--jsonl", type=Path, help="Optional append-only live result log.")
    parser.add_argument("--log-level", choices=("DEBUG", "INFO", "WARNING", "ERROR"), default="INFO")
    return parser


def direct_run_menu() -> Optional[str]:
    """Select an operation when PyCharm runs the file with no parameters."""

    print("\nG2 203 v3 Stable - Camera to Base (GDK 4.1.5, READ ONLY)")
    print("Head pitch prerequisite: 19.99 deg; this program never moves the head.")
    print("[1] SDK / TF Probe")
    print("[2] A/B/C 76 mm Physical Validation")
    print("[3] Coordinate Chain Diagnosis (recommended next test)")
    print("[0] Exit")
    while True:
        try:
            choice = input("Select 0/1/2/3: ").strip()
        except EOFError:
            raise RuntimeError("Direct-run menu needs console input; use --mode for non-interactive automation")
        mapping = {"0": None, "1": "probe", "2": "live", "3": "diagnose"}
        if choice in mapping:
            return mapping[choice]
        print("Invalid selection. Enter 0, 1, 2, or 3.")


def validate_args(args: argparse.Namespace) -> None:
    if args.mode is None:
        raise ValueError("operation mode was not selected")
    if not 0.0 < args.confidence <= 1.0:
        raise ValueError("--confidence must be in (0,1]")
    if args.depth_radius < 1 or args.depth_radius > 50:
        raise ValueError("--depth-radius must be in [1,50]")
    if not 0 < args.min_depth_m < args.max_depth_m:
        raise ValueError("Depth range is invalid")
    if args.min_valid_pixels < 1:
        raise ValueError("--min-valid-pixels must be positive")
    if not 0.0 < args.min_valid_ratio <= 1.0:
        raise ValueError("--min-valid-ratio must be in (0,1]")
    if args.max_sync_ms <= 0 or args.camera_timeout_ms <= 0:
        raise ValueError("Timeout/sync limits must be positive")
    if not args.target_frame.strip() or args.target_frame == DEFAULT_BRIDGE_FRAME:
        raise ValueError("Target frame is empty or equals the bridge frame")
    if args.mode in ("live", "diagnose") and not args.accept_sdk_head_rgbd_frame:
        raise ValueError("CLI live/diagnose requires --accept-sdk-head-rgbd-frame; direct-run menu selection acknowledges provisional use")
    if args.max_tf_age_ms < 0 or args.init_wait < 0 or args.retry_delay < 0 or args.max_frames < 0:
        raise ValueError("Wait/age/frame limits cannot be negative")
    if args.expected_distance_mm <= 0:
        raise ValueError("--expected-distance-mm must be positive")
    if args.min_phase_samples < 2 or args.phase_window_samples < args.min_phase_samples:
        raise ValueError("phase sample limits are invalid")
    if args.registration_search_radius_px < 4 or args.registration_search_radius_px > 200:
        raise ValueError("--registration-search-radius-px must be in [4,200]")
    if args.registration_patch_radius_px < 1 or args.registration_patch_radius_px > 20:
        raise ValueError("--registration-patch-radius-px must be in [1,20]")
    if args.max_registration_residual_px <= 0:
        raise ValueError("--max-registration-residual-px must be positive")
    if args.window_width < 1000 or args.window_height < 650:
        raise ValueError("Display must be at least 1000x650")


def main(argv: Optional[Iterable[str]] = None) -> int:
    raw_argv = list(argv) if argv is not None else sys.argv[1:]
    args = build_parser().parse_args(raw_argv)
    logging.basicConfig(
        level=getattr(logging, args.log_level),
        format="%(asctime)s %(levelname)s %(name)s: %(message)s",
        stream=sys.stderr,
    )
    if args.mode is None:
        selected = direct_run_menu()
        if selected is None:
            LOGGER.info("Operator selected Exit; no GDK operation was started")
            return 0
        args.mode = selected
        if selected in ("live", "diagnose"):
            args.accept_sdk_head_rgbd_frame = True
    validate_args(args)
    LOGGER.info("Program=%s; mode=%s", PROGRAM, args.mode)
    LOGGER.info(
        "Manual prerequisite: G2 %s joint angle=%.2f deg; program does not move the head",
        HEAD_PITCH_JOINT_FUNCTION,
        HEAD_ANGLE_PREREQUISITE_DEG,
    )
    LOGGER.info("Safety boundary=READ_ONLY; CAMERA + DEPTH + TF QUERY ONLY; NO ROBOT/ARM/O10/BASE/HEAD MOTION")
    args.jsonl_handle = None
    if args.mode == "probe":
        return run_probe(args)

    model_path = resolve_model_path(args.model)
    LOGGER.info("Model path=%s", model_path)
    model, class_id = load_tray_model(model_path)
    if args.mode == "diagnose":
        try:
            return run_coordinate_diagnosis(args, model, class_id)
        finally:
            if args.display:
                cv2.destroyAllWindows()

    if args.jsonl:
        path = args.jsonl.expanduser().resolve()
        path.parent.mkdir(parents=True, exist_ok=True)
        args.jsonl_handle = path.open("a", encoding="utf-8", buffering=1)
    try:
        return run_live(args, model, class_id)
    finally:
        if args.jsonl_handle is not None:
            args.jsonl_handle.close()
        if args.display:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    signal.signal(signal.SIGINT, _signal_handler)
    signal.signal(signal.SIGTERM, _signal_handler)
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(130)
    except Exception as exc:
        LOGGER.exception("203 v3 failed: %s", exc)
        raise SystemExit(1)
