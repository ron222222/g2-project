#!/usr/bin/python3.10
# -*- coding: utf-8 -*-
"""203 - G2 tray Camera XYZ to base_link XYZ (read-only, no motion).

Pipeline:
    Head Color -> tray YOLO -> nearest Head Depth -> robust depth statistics
    -> live HeadDepth intrinsics -> Camera XYZ -> timestamped GDK TF
    -> base_link XYZ -> JSONL / diagnostics UI

Safety boundary:
    READ ONLY. This file creates only GDK Camera and TF objects. It never creates
    a Robot, chassis, arm, waist, gripper, O10, or motion-control object. TF is
    used only to query the current transform and cannot command robot motion.

The program reads current kHeadDepth intrinsics from GDK 4.1.5 at runtime. It
never falls back to historical fx/fy/cx/cy values. Color and depth are paired
with get_nearest_image() and rejected when their timestamp difference exceeds
--max-sync-ms. The first live run is a validation run: confirm image alignment,
depth units, valid-pixel ratio, and XYZ stability before accepting stage 203. The default TF source frame is the SDK-documented
``head_camera_link`` and must exist exactly in the live TF tree; it is never
replaced by a guessed historical offset.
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
import struct
import sys
import time
from collections import deque
from dataclasses import asdict, dataclass
from datetime import datetime
from pathlib import Path
from typing import Any, Deque, Dict, Iterable, Mapping, Optional, Sequence, Tuple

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
SKIP_BOOTSTRAP_ENV = "G2_203_SKIP_GDK_BOOTSTRAP"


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
    """Keep help and offline image mode usable without robot-network access."""

    return "--image" not in argv and "--help" not in argv and "-h" not in argv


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

LOGGER = logging.getLogger("g2_vision_203")
PROGRAM = "203_g2_tray_camera_to_base_v1"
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
DEFAULT_SOURCE_FRAME = "head_camera_link"
DEFAULT_TARGET_FRAME = "base_link"
DEFAULT_MAX_TF_AGE_MS = 250.0
HEAD_ANGLE_PREREQUISITE_DEG = 23.99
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


def available_tf_frames(tf: Any) -> Tuple[str, ...]:
    """Read the live TF tree once; never invent or silently substitute a frame."""

    names = tuple(sorted({str(name) for name in tf.get_all_frame_names()}))
    if not names:
        raise RuntimeError("Live TF tree returned no frame names")
    return names


def validate_tf_frames(tf: Any, source_frame: str, target_frame: str) -> Tuple[str, ...]:
    names = available_tf_frames(tf)
    missing = [frame for frame in (source_frame, target_frame) if frame not in names]
    if missing:
        related = [
            name for name in names
            if any(token in name.lower() for token in ("head", "camera", "rgb", "depth", "base"))
        ]
        raise RuntimeError(
            f"Required live TF frame(s) absent: {missing!r}. "
            f"Camera/base-related frames={related!r}. "
            "Set --source-frame only after confirming the exact HeadDepth optical frame."
        )
    if not bool(tf.can_transform(target_frame, source_frame)):
        raise RuntimeError(
            f"Live TF tree cannot transform {source_frame!r} -> {target_frame!r}"
        )
    return names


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
    source_frame: str,
    target_frame: str,
    query_mode: str,
    snapshot: Optional[TransformSnapshot] = None,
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
        source_frame=source_frame,
        target_frame=target_frame,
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
        "G2 VISION 203  |  CAMERA XYZ -> BASE_LINK XYZ  |  LIVE",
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
    lines = [
        f"Detected       : {result.detected}",
        f"Depth valid    : {result.depth_valid}",
        f"TF valid       : {result.tf_valid}",
        f"Confidence     : {result.confidence if result.confidence is not None else '--'}",
        f"Camera XYZ     : {camera_xyz}",
        f"Base XYZ       : {base_xyz}",
        f"TF frames      : {result.source_frame} -> {result.target_frame}",
        f"TF query       : {result.tf_query_mode}",
        f"TF age         : {result.tf_age_ms if result.tf_age_ms is not None else '--'} ms",
        f"TF translation : {result.tf_translation or '--'}",
        f"TF quat xyzw   : {result.tf_rotation_xyzw or '--'}",
        f"RGB/depth dt   : {result.sync_delta_ms if result.sync_delta_ms is not None else '--'} ms",
        f"Head prerequisite: {HEAD_ANGLE_PREREQUISITE_DEG:.2f} deg (manual)",
        f"Reject reason  : {result.reject_reason or '--'}",
        "Keys: Q/ESC quit",
    ]
    y = panel_y + 28
    for index, line in enumerate(lines):
        color_value = (255, 195, 70) if index in (2, 4, 5, 13) else (220, 228, 236)
        cv2.putText(
            canvas,
            line,
            (left_w + 20, y),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.48,
            color_value,
            1,
            cv2.LINE_AA,
        )
        y += 24

    cv2.rectangle(canvas, (0, height - footer), (width, height), (12, 15, 18), -1)
    cv2.putText(
        canvas,
        "203 READ-ONLY  |  CAMERA + TF QUERY ONLY  |  NO ROBOT / ARM / O10 / BASE / HEAD MOTION",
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


def run(args: argparse.Namespace, model: Any, class_id: int) -> int:
    agibot_gdk, module_file = import_current_gdk()
    LOGGER.info("GDK runtime=%s", json.dumps(runtime_diagnostics(module_file), ensure_ascii=False))
    initialized = False
    camera = None
    tf = None
    processed = 0
    last_rgb_timestamp = None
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
        frame_names = validate_tf_frames(tf, args.source_frame, args.target_frame)
        related_frames = [
            name for name in frame_names
            if any(token in name.lower() for token in ("head", "camera", "rgb", "depth", "base"))
        ]
        LOGGER.info("Live kHeadDepth intrinsics fx=%.9f fy=%.9f cx=%.9f cy=%.9f", *intrinsics)
        LOGGER.info(
            "Live TF validated: %s -> %s; query_mode=%s; related_frames=%s",
            args.source_frame,
            args.target_frame,
            args.tf_query_mode,
            related_frames,
        )
        LOGGER.info(
            "Safety boundary=READ_ONLY_CAMERA_AND_TF_QUERY; no Robot or motion objects created"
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
                    args.source_frame,
                    args.target_frame,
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
                    snapshot = query_transform_snapshot(
                        tf,
                        args.source_frame,
                        args.target_frame,
                        depth_result.frame_timestamp_ns,
                        args.tf_query_mode,
                        args.max_tf_age_ms,
                    )
                    base_xyz = apply_transform(
                        (
                            depth_result.camera_x,
                            depth_result.camera_y,
                            depth_result.camera_z,
                        ),
                        snapshot.translation,
                        snapshot.rotation_xyzw,
                    )
                    result = build_stage203_result(
                        depth_result,
                        args.source_frame,
                        args.target_frame,
                        args.tf_query_mode,
                        snapshot=snapshot,
                        base_xyz=base_xyz,
                    )
                except Exception as exc:
                    reason = f"tf_transform_failed:{exc.__class__.__name__}:{exc}"
                    LOGGER.warning("Frame rejected: %s", reason)
                    result = build_stage203_result(
                        depth_result,
                        args.source_frame,
                        args.target_frame,
                        args.tf_query_mode,
                        reject_reason=reason,
                    )

            print(result.to_json(), flush=True)
            processed += 1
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
                )
                cv2.imshow(args.window_name, dashboard)
                if cv2.waitKey(1) & 0xFF in (27, ord("q")):
                    break
            if args.max_frames > 0 and processed >= args.max_frames:
                break
        return 0
    finally:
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
    parser=argparse.ArgumentParser(
        description="203 G2 tray Camera XYZ -> base_link XYZ (read-only Camera + TF query; no motion)."
    )
    parser.add_argument("--model",help="Optional tray model override; defaults to the published 201 model.")
    parser.add_argument("--confidence",type=float,default=DEFAULT_CONFIDENCE)
    parser.add_argument("--device",help="Optional Ultralytics device, e.g. 0 or cpu.")
    parser.add_argument("--depth-radius",type=int,default=DEFAULT_DEPTH_RADIUS)
    parser.add_argument("--depth-unit",choices=("auto","m","mm"),default="auto")
    parser.add_argument("--min-depth-m",type=float,default=DEFAULT_MIN_DEPTH_M)
    parser.add_argument("--max-depth-m",type=float,default=DEFAULT_MAX_DEPTH_M)
    parser.add_argument("--min-valid-pixels",type=int,default=DEFAULT_MIN_VALID_PIXELS)
    parser.add_argument("--min-valid-ratio",type=float,default=DEFAULT_MIN_VALID_RATIO)
    parser.add_argument("--max-sync-ms",type=float,default=DEFAULT_MAX_SYNC_MS)
    parser.add_argument(
        "--source-frame",
        default=DEFAULT_SOURCE_FRAME,
        help="Exact live TF frame for the HeadDepth Camera XYZ; never guessed.",
    )
    parser.add_argument("--target-frame",default=DEFAULT_TARGET_FRAME)
    parser.add_argument(
        "--tf-query-mode",
        choices=("frame","latest"),
        default="frame",
        help="frame uses TF interpolation at the RGB timestamp; latest is diagnostic fallback.",
    )
    parser.add_argument(
        "--max-tf-age-ms",
        type=float,
        default=DEFAULT_MAX_TF_AGE_MS,
        help="Reject latest-mode TF older than this; 0 disables the age gate.",
    )
    parser.add_argument("--camera-timeout-ms",type=float,default=DEFAULT_CAMERA_TIMEOUT_MS)
    parser.add_argument("--init-wait",type=float,default=DEFAULT_INIT_WAIT_S)
    parser.add_argument("--retry-delay",type=float,default=DEFAULT_RETRY_DELAY_S)
    parser.add_argument("--max-frames",type=int,default=0,help="0 means run until stopped.")
    display=parser.add_mutually_exclusive_group()
    display.add_argument("--display",dest="display",action="store_true")
    display.add_argument("--no-display",dest="display",action="store_false")
    parser.set_defaults(display=True)
    parser.add_argument("--window-name",default="G2 Vision 203 - Tray Camera to Base")
    parser.add_argument("--window-width",type=int,default=DEFAULT_WINDOW_WIDTH)
    parser.add_argument("--window-height",type=int,default=DEFAULT_WINDOW_HEIGHT)
    parser.add_argument("--jsonl",type=Path,help="Optional append-only result log.")
    parser.add_argument("--log-level",choices=("DEBUG","INFO","WARNING","ERROR"),default="INFO")
    return parser


def validate_args(args: argparse.Namespace) -> None:
    if not 0.0 < args.confidence <= 1.0: raise ValueError("--confidence must be in (0,1]")
    if args.depth_radius < 1 or args.depth_radius > 50: raise ValueError("--depth-radius must be in [1,50]")
    if not 0 < args.min_depth_m < args.max_depth_m: raise ValueError("Depth range is invalid")
    if args.min_valid_pixels < 1: raise ValueError("--min-valid-pixels must be positive")
    if not 0.0 < args.min_valid_ratio <= 1.0: raise ValueError("--min-valid-ratio must be in (0,1]")
    if args.max_sync_ms <= 0 or args.camera_timeout_ms <= 0: raise ValueError("Timeout/sync limits must be positive")
    if not args.source_frame.strip() or not args.target_frame.strip(): raise ValueError("TF frame names cannot be empty")
    if args.source_frame == args.target_frame: raise ValueError("TF source and target frames must differ")
    if args.max_tf_age_ms < 0: raise ValueError("--max-tf-age-ms cannot be negative")
    if args.init_wait < 0 or args.retry_delay < 0 or args.max_frames < 0: raise ValueError("Wait/frame limits cannot be negative")
    if args.window_width < 1000 or args.window_height < 650: raise ValueError("Display must be at least 1000x650")


def main(argv: Optional[Iterable[str]]=None) -> int:
    args=build_parser().parse_args(list(argv) if argv is not None else None)
    logging.basicConfig(level=getattr(logging,args.log_level),format="%(asctime)s %(levelname)s %(name)s: %(message)s",stream=sys.stderr)
    validate_args(args)
    model_path=resolve_model_path(args.model)
    LOGGER.info("Program=%s",PROGRAM); LOGGER.info("Model path=%s",model_path)
    LOGGER.info(
        "Manual prerequisite: G2 Head angle=%.2f deg; program does not move the head",
        HEAD_ANGLE_PREREQUISITE_DEG,
    )
    LOGGER.info(
        "Safety boundary=READ_ONLY; CAMERA + DEPTH + TF QUERY ONLY; "
        "NO ROBOT/ARM/O10/BASE/HEAD MOTION"
    )
    model,class_id=load_tray_model(model_path)
    args.jsonl_handle=None
    if args.jsonl:
        path=args.jsonl.expanduser().resolve(); path.parent.mkdir(parents=True,exist_ok=True); args.jsonl_handle=path.open("a",encoding="utf-8",buffering=1)
    try: return run(args,model,class_id)
    finally:
        if args.jsonl_handle is not None: args.jsonl_handle.close()
        if args.display: cv2.destroyAllWindows()


if __name__=="__main__":
    signal.signal(signal.SIGINT,_signal_handler); signal.signal(signal.SIGTERM,_signal_handler)
    try: raise SystemExit(main())
    except KeyboardInterrupt: raise SystemExit(130)
    except Exception as exc:
        LOGGER.exception("203 failed: %s",exc); raise SystemExit(1)
