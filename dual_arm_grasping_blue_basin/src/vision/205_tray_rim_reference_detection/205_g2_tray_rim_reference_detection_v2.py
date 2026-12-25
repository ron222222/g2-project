#!/usr/bin/python3.10
# -*- coding: utf-8 -*-
"""205 v2 - Tray rim reference detection (RGB only, read-only).

Purpose
-------
Find the midpoint of each of the tray's two 440 mm long rim edges and display
left/right reference points for the future dual-arm grasping pipeline.

This stage deliberately does NOT read Depth, query TF, calculate Base XYZ, or
control any robot component.  It creates only a read-only GDK HeadColor camera.
The points produced here are visual references, not robot targets.

Direct PyCharm Run needs no script parameters or IDE environment edits.  The
bootstrap pins the verified system libexpat before re-execing Python, avoiding
the Python/GDK libexpat symbol conflict seen in 205 v1.  Press Q or ESC to stop
and save a JSON report under ``reports/``.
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
# 真机上已经通过终端 LD_PRELOAD 测试的系统 Expat 路径；只在重启新 Python 时生效。
# 绝不替换/删除 GDK 或系统库，绝不在已加载库的当前进程里尝试补救。
SYSTEM_EXPAT = Path("/usr/lib/x86_64-linux-gnu/libexpat.so.1")
AORTA_LOCATOR_PREFIX = "10.42.1."
AORTA_DISCOVERY_URI = "http://10.42.1.101:2379"
AORTA_DISPATCHER_THREAD_NUM = "6"
BOOTSTRAP_MARKER = "G2_205_V2_GDK415_BOOTSTRAPPED"
SKIP_BOOTSTRAP_ENV = "G2_205_V2_SKIP_GDK_BOOTSTRAP"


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


def _system_expat_preload(current: Optional[str] = None) -> str:
    """把已验证的系统 Expat 放在所有其他预加载库之前。

    LD_PRELOAD 支持空白和冒号分隔；如已显式加载其他 Expat，拒绝猜测混用方式。
    只构造下一进程的环境，不在当前进程 dlopen 或修改全局库路径。
    """
    if not SYSTEM_EXPAT.is_file() or not os.access(SYSTEM_EXPAT, os.R_OK):
        raise GDKBootstrapConfigurationError(
            f"Verified system Expat is missing or unreadable: {SYSTEM_EXPAT}; "
            "do not modify system/GDK libraries."
        )
    existing = (current if current is not None else os.environ.get("LD_PRELOAD", ""))
    tokens = existing.replace(":", " ").split()
    selected = str(SYSTEM_EXPAT)
    for token in tokens:
        if "libexpat.so" in Path(token).name and _resolved(Path(token)) != _resolved(SYSTEM_EXPAT):
            raise GDKBootstrapConfigurationError(
                f"Conflicting preloaded Expat: {token!r}; expected {selected!r}. "
                "Remove the conflicting LD_PRELOAD entry outside this program before retrying."
            )
    return " ".join([selected] + [token for token in tokens if token != selected])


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
        "LD_PRELOAD": _system_expat_preload(),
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
    """Re-exec once with GDK 4.1.5 and the known-working system Expat preload."""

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
        f"system Expat preloaded={SYSTEM_EXPAT}; "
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

    return "--help" not in argv and "-h" not in argv and "--self-test" not in argv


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
        "ld_preload": os.environ.get("LD_PRELOAD", ""),
        "locator_ip": os.environ.get("LOCATOR_IP", ""),
        "aorta_discovery_uri": os.environ.get("AORTA_DISCOVERY_URI", ""),
        "aorta_dispatcher_thread_num": os.environ.get("AORTA_DISPATCHER_THREAD_NUM", ""),
        "gdk_module_file": str(module_file) if module_file is not None else None,
        "expected_gdk_module_file": str(EXPECTED_GDK_INIT),
        "bootstrap_marker": os.environ.get(BOOTSTRAP_MARKER, ""),
    }


LOGGER = logging.getLogger("g2_vision_205_v2")
PROGRAM = "205_g2_tray_rim_reference_detection_v2"
STAGE = 205
GDK_TARGET_VERSION = "4.1.5"
DEFAULT_MODEL_RELATIVE = Path("..") / "201_yolo_detection" / "models" / "tray" / "best.pt"
DEFAULT_CONFIDENCE = 0.50
DEFAULT_CAMERA_TIMEOUT_MS = 1000.0
DEFAULT_INIT_WAIT_S = 2.0
DEFAULT_RETRY_DELAY_S = 0.03
DEFAULT_WINDOW_WIDTH = 1440
DEFAULT_WINDOW_HEIGHT = 900
DEFAULT_HEAD_PITCH_DEG = 19.99
DEFAULT_GREEN_H_MIN = 25
DEFAULT_GREEN_H_MAX = 100
DEFAULT_SAT_MIN = 42
DEFAULT_VALUE_MIN = 28
DEFAULT_MIN_CONTOUR_AREA_RATIO = 0.08
DEFAULT_MAX_CONTOUR_AREA_RATIO = 1.0
DEFAULT_MIN_SOLIDITY = 0.72
DEFAULT_MIN_ASPECT_RATIO = 1.05
DEFAULT_MAX_ASPECT_RATIO = 2.60
DEFAULT_MIN_REFERENCE_X_SEPARATION_RATIO = 0.12
DEFAULT_MAX_REFERENCE_VERTICAL_SLOPE = 1.75
_STOP_REQUESTED = False


@dataclass(frozen=True)
class Detection201Input:
    detected: bool
    bbox: Optional[Tuple[int, int, int, int]]
    center_pixel: Optional[Tuple[int, int]]
    confidence: Optional[float]
    reject_reason: Optional[str]


@dataclass(frozen=True)
class RimDetection205:
    stage: int
    timestamp_ns: int
    detected: bool
    geometry_valid: bool
    confidence: Optional[float]
    bbox_rgb: Optional[Tuple[int, int, int, int]]
    contour_area_ratio: Optional[float]
    mask_coverage_ratio: Optional[float]
    contour_solidity: Optional[float]
    rotated_box_corners_px: Optional[Tuple[Tuple[float, float], ...]]
    long_edge_lengths_px: Optional[Tuple[float, float]]
    short_edge_lengths_px: Optional[Tuple[float, float]]
    pixel_aspect_ratio: Optional[float]
    long_axis_angle_deg: Optional[float]
    left_reference_px: Optional[Tuple[float, float]]
    right_reference_px: Optional[Tuple[float, float]]
    reference_separation_px: Optional[float]
    reference_horizontal_separation_px: Optional[float]
    method: str
    safety_boundary: str
    reject_reason: Optional[str]

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)

    def to_json(self) -> str:
        return json.dumps(self.to_dict(), ensure_ascii=False, separators=(",", ":"))


@dataclass(frozen=True)
class RimDetectorConfig:
    green_h_min: int = DEFAULT_GREEN_H_MIN
    green_h_max: int = DEFAULT_GREEN_H_MAX
    saturation_min: int = DEFAULT_SAT_MIN
    value_min: int = DEFAULT_VALUE_MIN
    min_contour_area_ratio: float = DEFAULT_MIN_CONTOUR_AREA_RATIO
    max_contour_area_ratio: float = DEFAULT_MAX_CONTOUR_AREA_RATIO
    min_solidity: float = DEFAULT_MIN_SOLIDITY
    min_aspect_ratio: float = DEFAULT_MIN_ASPECT_RATIO
    max_aspect_ratio: float = DEFAULT_MAX_ASPECT_RATIO
    min_reference_x_separation_ratio: float = DEFAULT_MIN_REFERENCE_X_SEPARATION_RATIO
    max_reference_vertical_slope: float = DEFAULT_MAX_REFERENCE_VERTICAL_SLOPE


class DetectionSummary:
    def __init__(self) -> None:
        self.started_at_utc = utc_now_iso()
        self.ended_at_utc: Optional[str] = None
        self.stop_reason = "unknown"
        self.frames = 0
        self.yolo_detected_frames = 0
        self.geometry_valid_frames = 0
        self.reject_counts: Dict[str, int] = {}
        self.reference_separations: List[float] = []
        self.aspect_ratios: List[float] = []
        self.latest_valid: Optional[Dict[str, Any]] = None

    def record(self, result: RimDetection205) -> None:
        self.frames += 1
        if result.detected:
            self.yolo_detected_frames += 1
        if result.geometry_valid:
            self.geometry_valid_frames += 1
            if result.reference_separation_px is not None:
                self.reference_separations.append(result.reference_separation_px)
            if result.pixel_aspect_ratio is not None:
                self.aspect_ratios.append(result.pixel_aspect_ratio)
            self.latest_valid = result.to_dict()
        else:
            reason = result.reject_reason or "unknown"
            self.reject_counts[reason] = self.reject_counts.get(reason, 0) + 1

    def finish(self, reason: str) -> None:
        self.stop_reason = reason
        self.ended_at_utc = utc_now_iso()

    def report(self, args: argparse.Namespace, model_path: Path, module_file: Path) -> Dict[str, Any]:
        return {
            "program": PROGRAM,
            "stage": STAGE,
            "mode": "tray_rim_reference_detection",
            "created_at_utc": utc_now_iso(),
            "session_started_at_utc": self.started_at_utc,
            "session_ended_at_utc": self.ended_at_utc,
            "stop_reason": self.stop_reason,
            "status": "COMPLETE" if self.frames > 0 else "NO_FRAMES",
            "output_contract": {
                "target": "midpoints of the two 440 mm long tray rim edges",
                "labels": ["left_reference_px", "right_reference_px"],
                "coordinate_system": "HeadColor image pixels",
                "robot_target": False,
                "depth_used": False,
                "tf_used": False,
                "base_xyz_available": False,
            },
            "safety_boundary": "READ_ONLY_HEAD_COLOR; NO_DEPTH; NO_TF; NO_ROBOT_ARM_O10_BASE_HEAD_MOTION",
            "gdk_target_version": GDK_TARGET_VERSION,
            "gdk_runtime": runtime_diagnostics(module_file),
            "manual_head_pitch_prerequisite_deg": DEFAULT_HEAD_PITCH_DEG,
            "model_path": str(model_path),
            "configuration": {
                "confidence_threshold": args.confidence,
                "detector": asdict(detector_config_from_args(args)),
            },
            "statistics": {
                "frames": self.frames,
                "yolo_detected_frames": self.yolo_detected_frames,
                "geometry_valid_frames": self.geometry_valid_frames,
                "geometry_valid_ratio": self.geometry_valid_frames / self.frames if self.frames else 0.0,
                "reject_counts": self.reject_counts,
                "reference_separation_px": scalar_statistics(self.reference_separations),
                "pixel_aspect_ratio": scalar_statistics(self.aspect_ratios),
            },
            "latest_valid_result": self.latest_valid,
            "interpretation_notes": [
                "Stage 205 verifies RGB rim geometry only; it does not authorize robot motion.",
                "Stage 206 must independently validate Depth in two rim ROIs and reject background and basin-bottom surfaces.",
                "Stage 207 must convert both accepted points to Base XYZ and validate spacing, height difference, and stability.",
                "Stage 204 Stable Gate must finally accept or reject both points together.",
            ],
        }


def utc_now_iso() -> str:
    return datetime.utcnow().isoformat(timespec="milliseconds") + "Z"


def scalar_statistics(values: Sequence[float]) -> Optional[Dict[str, float]]:
    finite = [float(v) for v in values if math.isfinite(float(v))]
    if not finite:
        return None
    return {
        "count": len(finite),
        "minimum": min(finite),
        "mean": statistics.fmean(finite),
        "median": statistics.median(finite),
        "maximum": max(finite),
        "population_std": statistics.pstdev(finite) if len(finite) > 1 else 0.0,
    }


def _signal_handler(signum: int, _frame: Any) -> None:
    global _STOP_REQUESTED
    _STOP_REQUESTED = True
    LOGGER.info("Stop requested by signal %s", signum)


def _enum_text(value: Any) -> str:
    name = getattr(value, "name", None)
    return str(name if name is not None else value).upper()


def decode_gdk_color(image: Any) -> np.ndarray:
    if image is None:
        raise ValueError("GDK returned no HeadColor image")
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
        raise RuntimeError(f"205 requires the published one-class tray model; classes={names!r}")
    LOGGER.info("Model classes=%s; tray class id=%d", names, tray_ids[0])
    return model, tray_ids[0]


def detect_tray(
    model: Any,
    frame: np.ndarray,
    class_id: int,
    confidence: float,
    device: Optional[str],
) -> Detection201Input:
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


def detector_config_from_args(args: argparse.Namespace) -> RimDetectorConfig:
    return RimDetectorConfig(
        green_h_min=args.green_h_min,
        green_h_max=args.green_h_max,
        saturation_min=args.saturation_min,
        value_min=args.value_min,
        min_contour_area_ratio=args.min_contour_area_ratio,
        max_contour_area_ratio=args.max_contour_area_ratio,
        min_solidity=args.min_solidity,
        min_aspect_ratio=args.min_aspect_ratio,
        max_aspect_ratio=args.max_aspect_ratio,
        min_reference_x_separation_ratio=args.min_reference_x_separation_ratio,
        max_reference_vertical_slope=args.max_reference_vertical_slope,
    )


def build_green_mask(roi: np.ndarray, config: RimDetectorConfig) -> np.ndarray:
    """Build a conservative tray-color mask; no point is emitted from color alone."""
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    lower = np.array([config.green_h_min, config.saturation_min, config.value_min], dtype=np.uint8)
    upper = np.array([config.green_h_max, 255, 255], dtype=np.uint8)
    hsv_mask = cv2.inRange(hsv, lower, upper)

    b, g, r = cv2.split(roi.astype(np.int16))
    green_dominant = ((g >= r + 8) & (g >= b + 5)).astype(np.uint8) * 255
    mask = cv2.bitwise_and(hsv_mask, green_dominant)

    scale = max(3, int(round(min(roi.shape[:2]) * 0.018)))
    if scale % 2 == 0:
        scale += 1
    close_kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (scale, scale))
    open_size = max(3, scale // 2 * 2 + 1)
    open_kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (open_size, open_size))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, close_kernel, iterations=2)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, open_kernel, iterations=1)
    return mask


def order_box_corners(points: np.ndarray) -> np.ndarray:
    center = np.mean(points, axis=0)
    angles = np.arctan2(points[:, 1] - center[1], points[:, 0] - center[0])
    return points[np.argsort(angles)]


def normalized_line_angle_deg(start: np.ndarray, end: np.ndarray) -> float:
    angle = math.degrees(math.atan2(float(end[1] - start[1]), float(end[0] - start[0])))
    return angle % 180.0


def invalid_rim_result(
    timestamp_ns: int,
    detection: Detection201Input,
    reason: str,
    *,
    method: str = "yolo_bbox_plus_green_contour_min_area_rect",
    mask_coverage_ratio: Optional[float] = None,
) -> RimDetection205:
    return RimDetection205(
        stage=STAGE,
        timestamp_ns=timestamp_ns,
        detected=detection.detected,
        geometry_valid=False,
        confidence=detection.confidence,
        bbox_rgb=detection.bbox,
        contour_area_ratio=None,
        mask_coverage_ratio=mask_coverage_ratio,
        contour_solidity=None,
        rotated_box_corners_px=None,
        long_edge_lengths_px=None,
        short_edge_lengths_px=None,
        pixel_aspect_ratio=None,
        long_axis_angle_deg=None,
        left_reference_px=None,
        right_reference_px=None,
        reference_separation_px=None,
        reference_horizontal_separation_px=None,
        method=method,
        safety_boundary="READ_ONLY_HEAD_COLOR; NO_DEPTH; NO_TF; NO_MOTION",
        reject_reason=reason,
    )


def detect_rim_references(
    frame: np.ndarray,
    detection: Detection201Input,
    timestamp_ns: int,
    config: RimDetectorConfig,
) -> Tuple[RimDetection205, Optional[np.ndarray], Optional[np.ndarray]]:
    """Return the two long-edge midpoints, contour, and full-frame mask preview."""
    if not detection.detected or detection.bbox is None:
        return invalid_rim_result(timestamp_ns, detection, detection.reject_reason or "tray_not_detected"), None, None

    x1, y1, x2, y2 = detection.bbox
    bbox_width, bbox_height = x2 - x1, y2 - y1
    if bbox_width < 40 or bbox_height < 40:
        return invalid_rim_result(timestamp_ns, detection, "bbox_too_small"), None, None

    # Ignore a very thin bbox boundary band; YOLO box edges can contain unrelated background.
    margin = max(2, int(round(min(bbox_width, bbox_height) * 0.015)))
    rx1, ry1 = x1 + margin, y1 + margin
    rx2, ry2 = x2 - margin, y2 - margin
    if rx2 <= rx1 or ry2 <= ry1:
        return invalid_rim_result(timestamp_ns, detection, "bbox_inner_roi_invalid"), None, None
    roi = frame[ry1:ry2, rx1:rx2]
    mask = build_green_mask(roi, config)
    mask_coverage = float(np.count_nonzero(mask)) / float(mask.size)
    if mask_coverage < config.min_contour_area_ratio * 0.55:
        return invalid_rim_result(
            timestamp_ns, detection, "insufficient_green_tray_pixels", mask_coverage_ratio=mask_coverage
        ), None, _full_frame_mask(frame.shape[:2], mask, rx1, ry1)

    contours, _hierarchy = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return invalid_rim_result(
            timestamp_ns, detection, "no_green_contour", mask_coverage_ratio=mask_coverage
        ), None, _full_frame_mask(frame.shape[:2], mask, rx1, ry1)

    roi_area = float(roi.shape[0] * roi.shape[1])
    candidates = []
    for contour in contours:
        area = float(cv2.contourArea(contour))
        area_ratio = area / roi_area if roi_area > 0 else 0.0
        if not config.min_contour_area_ratio <= area_ratio <= config.max_contour_area_ratio:
            continue
        hull = cv2.convexHull(contour)
        hull_area = float(cv2.contourArea(hull))
        solidity = area / hull_area if hull_area > 0 else 0.0
        if solidity < config.min_solidity:
            continue
        rect = cv2.minAreaRect(hull)
        rw, rh = float(rect[1][0]), float(rect[1][1])
        short_dim, long_dim = sorted((rw, rh))
        if short_dim < 12.0 or long_dim < 25.0:
            continue
        aspect = long_dim / short_dim
        if not config.min_aspect_ratio <= aspect <= config.max_aspect_ratio:
            continue
        score = area_ratio * solidity
        candidates.append((score, contour, hull, area_ratio, solidity, rect, aspect))

    if not candidates:
        return invalid_rim_result(
            timestamp_ns, detection, "no_plausible_tray_contour", mask_coverage_ratio=mask_coverage
        ), None, _full_frame_mask(frame.shape[:2], mask, rx1, ry1)

    _score, contour, hull, area_ratio, solidity, rect, aspect = max(candidates, key=lambda item: item[0])
    box_local = order_box_corners(cv2.boxPoints(rect).astype(np.float64))
    side_vectors = [box_local[(i + 1) % 4] - box_local[i] for i in range(4)]
    side_lengths = [float(np.linalg.norm(vector)) for vector in side_vectors]
    long_indices = sorted(range(4), key=lambda index: side_lengths[index], reverse=True)[:2]
    if (long_indices[0] - long_indices[1]) % 2 != 0:
        return invalid_rim_result(
            timestamp_ns, detection, "long_edges_not_opposite", mask_coverage_ratio=mask_coverage
        ), None, _full_frame_mask(frame.shape[:2], mask, rx1, ry1)

    long_midpoints_local = [
        (box_local[index] + box_local[(index + 1) % 4]) / 2.0 for index in long_indices
    ]
    long_edges = [(box_local[index], box_local[(index + 1) % 4]) for index in long_indices]
    long_midpoints_global = [point + np.array([rx1, ry1], dtype=np.float64) for point in long_midpoints_local]
    left, right = sorted(long_midpoints_global, key=lambda point: (float(point[0]), float(point[1])))
    delta = right - left
    separation = float(np.linalg.norm(delta))
    horizontal_separation = float(abs(delta[0]))
    vertical_separation = float(abs(delta[1]))
    if horizontal_separation < config.min_reference_x_separation_ratio * bbox_width:
        return invalid_rim_result(
            timestamp_ns, detection, "reference_points_not_left_right_separated", mask_coverage_ratio=mask_coverage
        ), None, _full_frame_mask(frame.shape[:2], mask, rx1, ry1)
    slope = vertical_separation / max(horizontal_separation, 1e-6)
    if slope > config.max_reference_vertical_slope:
        return invalid_rim_result(
            timestamp_ns, detection, "reference_pair_orientation_unexpected", mask_coverage_ratio=mask_coverage
        ), None, _full_frame_mask(frame.shape[:2], mask, rx1, ry1)

    short_indices = [index for index in range(4) if index not in long_indices]
    box_global = box_local + np.array([rx1, ry1], dtype=np.float64)
    contour_global = contour + np.array([[[rx1, ry1]]], dtype=contour.dtype)
    long_angle = normalized_line_angle_deg(long_edges[0][0], long_edges[0][1])
    result = RimDetection205(
        stage=STAGE,
        timestamp_ns=timestamp_ns,
        detected=True,
        geometry_valid=True,
        confidence=detection.confidence,
        bbox_rgb=detection.bbox,
        contour_area_ratio=area_ratio,
        mask_coverage_ratio=mask_coverage,
        contour_solidity=solidity,
        rotated_box_corners_px=tuple((float(p[0]), float(p[1])) for p in box_global),
        long_edge_lengths_px=tuple(sorted((side_lengths[i] for i in long_indices))),
        short_edge_lengths_px=tuple(sorted((side_lengths[i] for i in short_indices))),
        pixel_aspect_ratio=aspect,
        long_axis_angle_deg=long_angle,
        left_reference_px=(float(left[0]), float(left[1])),
        right_reference_px=(float(right[0]), float(right[1])),
        reference_separation_px=separation,
        reference_horizontal_separation_px=horizontal_separation,
        method="yolo_bbox_plus_green_contour_min_area_rect",
        safety_boundary="READ_ONLY_HEAD_COLOR; NO_DEPTH; NO_TF; NO_MOTION",
        reject_reason=None,
    )
    return result, contour_global, _full_frame_mask(frame.shape[:2], mask, rx1, ry1)


def _full_frame_mask(
    frame_shape: Sequence[int], mask: np.ndarray, x: int, y: int
) -> np.ndarray:
    full = np.zeros((int(frame_shape[0]), int(frame_shape[1])), dtype=np.uint8)
    h, w = mask.shape[:2]
    full[y : y + h, x : x + w] = mask
    return full


def fit_view(image: np.ndarray, target_width: int, target_height: int) -> np.ndarray:
    output = np.full((target_height, target_width, 3), (18, 21, 25), dtype=np.uint8)
    if image.ndim == 2:
        image = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    ih, iw = image.shape[:2]
    scale = min(target_width / iw, target_height / ih)
    resized = cv2.resize(image, (max(1, int(iw * scale)), max(1, int(ih * scale))))
    rh, rw = resized.shape[:2]
    y0, x0 = (target_height - rh) // 2, (target_width - rw) // 2
    output[y0 : y0 + rh, x0 : x0 + rw] = resized
    return output


def render_dashboard(
    frame: np.ndarray,
    mask: Optional[np.ndarray],
    contour: Optional[np.ndarray],
    result: RimDetection205,
    width: int,
    height: int,
) -> np.ndarray:
    canvas = np.full((height, width, 3), (24, 27, 32), dtype=np.uint8)
    header, footer = 70, 56
    content_h = height - header - footer
    left_w = int(width * 0.68)
    right_w = width - left_w
    status_color = (55, 220, 80) if result.geometry_valid else (60, 90, 245)

    cv2.rectangle(canvas, (0, 0), (width, header), (34, 39, 47), -1)
    cv2.putText(canvas, "G2 VISION 205 v2 | TRAY RIM REFERENCE DETECTION", (22, 44),
                cv2.FONT_HERSHEY_SIMPLEX, 0.82, (242, 245, 248), 2, cv2.LINE_AA)
    cv2.putText(canvas, "TWO REFERENCES" if result.geometry_valid else "NO VALID GEOMETRY",
                (width - 330, 44), cv2.FONT_HERSHEY_SIMPLEX, 0.68, status_color, 2, cv2.LINE_AA)

    annotated = frame.copy()
    if result.bbox_rgb:
        x1, y1, x2, y2 = result.bbox_rgb
        cv2.rectangle(annotated, (x1, y1), (x2, y2), (60, 210, 255), 2)
    if contour is not None:
        cv2.drawContours(annotated, [contour], -1, (40, 240, 40), 2)
    if result.rotated_box_corners_px:
        box = np.array(result.rotated_box_corners_px, dtype=np.int32).reshape((-1, 1, 2))
        cv2.polylines(annotated, [box], True, (255, 180, 40), 2, cv2.LINE_AA)
    for label, point, color in (
        ("LEFT 440mm EDGE MID", result.left_reference_px, (255, 80, 80)),
        ("RIGHT 440mm EDGE MID", result.right_reference_px, (80, 80, 255)),
    ):
        if point is None:
            continue
        p = (int(round(point[0])), int(round(point[1])))
        cv2.circle(annotated, p, 10, color, 3, cv2.LINE_AA)
        cv2.drawMarker(annotated, p, color, cv2.MARKER_CROSS, 26, 2, cv2.LINE_AA)
        cv2.putText(annotated, label, (p[0] + 12, p[1] - 12), cv2.FONT_HERSHEY_SIMPLEX,
                    0.48, color, 2, cv2.LINE_AA)
    if result.left_reference_px and result.right_reference_px:
        lp = tuple(int(round(v)) for v in result.left_reference_px)
        rp = tuple(int(round(v)) for v in result.right_reference_px)
        cv2.line(annotated, lp, rp, (255, 255, 0), 2, cv2.LINE_AA)

    canvas[header : header + content_h, :left_w] = fit_view(annotated, left_w, content_h)
    top_h = content_h // 3
    mask_view = mask if mask is not None else np.zeros(frame.shape[:2], dtype=np.uint8)
    canvas[header : header + top_h, left_w:] = fit_view(mask_view, right_w, top_h)
    panel_y = header + top_h
    cv2.rectangle(canvas, (left_w, panel_y), (width, height - footer), (31, 35, 42), -1)

    left_text = "--" if result.left_reference_px is None else f"({result.left_reference_px[0]:.1f}, {result.left_reference_px[1]:.1f})"
    right_text = "--" if result.right_reference_px is None else f"({result.right_reference_px[0]:.1f}, {result.right_reference_px[1]:.1f})"
    lines = [
        f"YOLO detected : {result.detected}",
        f"Geometry valid: {result.geometry_valid}",
        f"Confidence    : {result.confidence if result.confidence is not None else '--'}",
        f"Left ref px   : {left_text}",
        f"Right ref px  : {right_text}",
        f"Separation px : {result.reference_separation_px if result.reference_separation_px is not None else '--'}",
        f"Aspect ratio  : {result.pixel_aspect_ratio if result.pixel_aspect_ratio is not None else '--'}",
        f"Long axis deg : {result.long_axis_angle_deg if result.long_axis_angle_deg is not None else '--'}",
        f"Mask coverage : {result.mask_coverage_ratio if result.mask_coverage_ratio is not None else '--'}",
        f"Solidity      : {result.contour_solidity if result.contour_solidity is not None else '--'}",
        f"Reject reason : {result.reject_reason or '--'}",
        "Output        : RGB reference pixels only",
        "Depth / TF    : NOT USED in stage 205",
        "Q / ESC       : save report and exit",
    ]
    y = panel_y + 30
    for index, line in enumerate(lines):
        color = (255, 200, 70) if index in (1, 3, 4, 10) else (220, 228, 236)
        cv2.putText(canvas, line, (left_w + 18, y), cv2.FONT_HERSHEY_SIMPLEX,
                    0.45, color, 1, cv2.LINE_AA)
        y += 25

    cv2.rectangle(canvas, (0, height - footer), (width, height), (12, 15, 18), -1)
    cv2.putText(canvas, "205 READ-ONLY HEAD COLOR | NO DEPTH | NO TF | NO ROBOT / ARM / O10 / BASE / HEAD MOTION",
                (24, height - footer + 37), cv2.FONT_HERSHEY_SIMPLEX, 0.58,
                (0, 230, 255), 2, cv2.LINE_AA)
    return canvas


def resolve_model_path(value: Optional[str]) -> Path:
    path = Path(value).expanduser().resolve() if value else (Path(__file__).resolve().parent / DEFAULT_MODEL_RELATIVE).resolve()
    if not path.is_file():
        raise RuntimeError(f"Published tray model does not exist: {path}")
    return path


def default_report_path() -> Path:
    stamp = datetime.utcnow().strftime("%Y%m%d_%H%M%S_%f")
    # 与该料盆项目的其他日志归档位置保持一致；不写入205源码子目录。
    project_root = Path(__file__).resolve().parents[3]
    return project_root / "reports" / "runtime_logs" / f"205_v2_rim_reference_detection_{stamp}.json"


def write_report(report: Mapping[str, Any], requested: Optional[Path]) -> Path:
    path = requested.expanduser().resolve() if requested else default_report_path()
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    temporary.replace(path)
    return path


def run_live(args: argparse.Namespace, model: Any, class_id: int, model_path: Path) -> int:
    agibot_gdk, module_file = import_current_gdk()
    LOGGER.info("GDK runtime=%s", json.dumps(runtime_diagnostics(module_file), ensure_ascii=False))
    initialized = False
    camera = None
    last_timestamp = None
    summary = DetectionSummary()
    config = detector_config_from_args(args)
    stop_reason = "unknown"
    last_status_log = 0.0
    jsonl_handle = None
    try:
        init_result = agibot_gdk.gdk_init()
        if init_result != agibot_gdk.GDKRes.kSuccess:
            raise RuntimeError(f"GDK initialization failed: {init_result!r}")
        initialized = True
        # Safety boundary: the only GDK device object is a read-only HeadColor camera.
        camera = agibot_gdk.Camera([agibot_gdk.CameraType.kHeadColor])
        time.sleep(args.init_wait)
        LOGGER.info("Program=%s; stage=205; RGB-only dual-rim reference detection", PROGRAM)
        LOGGER.info("Manual prerequisite: head pitch %.2f deg; this program never moves the head", DEFAULT_HEAD_PITCH_DEG)
        LOGGER.info("Safety=READ_ONLY_HEAD_COLOR; NO DEPTH; NO TF; NO ROBOT/ARM/O10/BASE/HEAD MOTION")
        if args.display:
            flags = cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO | getattr(cv2, "WINDOW_GUI_NORMAL", 0)
            cv2.namedWindow(args.window_name, flags)
            cv2.resizeWindow(args.window_name, args.window_width, args.window_height)
            cv2.moveWindow(args.window_name, 20, 20)
        if args.jsonl:
            args.jsonl.expanduser().resolve().parent.mkdir(parents=True, exist_ok=True)
            jsonl_handle = args.jsonl.expanduser().resolve().open("a", encoding="utf-8", buffering=1)

        while not _STOP_REQUESTED:
            image = camera.get_latest_image(agibot_gdk.CameraType.kHeadColor, float(args.camera_timeout_ms))
            if image is None:
                LOGGER.warning("No HeadColor image received; retrying")
                time.sleep(args.retry_delay)
                continue
            timestamp_ns = int(getattr(image, "timestamp_ns", 0))
            if timestamp_ns and timestamp_ns == last_timestamp:
                time.sleep(args.retry_delay)
                continue
            last_timestamp = timestamp_ns
            frame = decode_gdk_color(image)
            detection = detect_tray(model, frame, class_id, args.confidence, args.device)
            result, contour, mask = detect_rim_references(frame, detection, timestamp_ns, config)
            summary.record(result)
            if jsonl_handle is not None:
                jsonl_handle.write(result.to_json() + "\n")
            now = time.monotonic()
            if now - last_status_log >= 1.0:
                LOGGER.info(
                    "geometry_valid=%s left=%s right=%s separation_px=%s reject=%s",
                    result.geometry_valid,
                    result.left_reference_px,
                    result.right_reference_px,
                    result.reference_separation_px,
                    result.reject_reason,
                )
                last_status_log = now
            if args.display:
                dashboard = render_dashboard(frame, mask, contour, result, args.window_width, args.window_height)
                cv2.imshow(args.window_name, dashboard)
                key = cv2.waitKey(1) & 0xFF
                if key in (27, ord("q"), ord("Q")):
                    stop_reason = "operator_q_or_escape"
                    break
            if args.max_frames > 0 and summary.frames >= args.max_frames:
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
        summary.finish(stop_reason)
        try:
            report_path = write_report(summary.report(args, model_path, module_file), args.report)
            LOGGER.info("205 report=%s; valid=%d/%d", report_path, summary.geometry_valid_frames, summary.frames)
        except Exception as exc:
            LOGGER.exception("Unable to write 205 report: %s", exc)
        if jsonl_handle is not None:
            jsonl_handle.close()
        if camera is not None:
            try:
                camera.close_camera()
            except Exception as exc:
                LOGGER.warning("Camera cleanup failed: %s", exc)
        if initialized:
            try:
                release_result = agibot_gdk.gdk_release()
                if release_result != agibot_gdk.GDKRes.kSuccess:
                    LOGGER.warning("GDK release returned: %r", release_result)
            except Exception as exc:
                LOGGER.warning("GDK cleanup failed: %s", exc)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="205 v2: detect and display two 440 mm long-rim midpoint references (RGB only; no motion)."
    )
    parser.add_argument("--self-test", action="store_true", help="Run offline synthetic geometry tests and exit.")
    parser.add_argument("--model", help="Optional tray model override; defaults to the published 201 model.")
    parser.add_argument("--confidence", type=float, default=DEFAULT_CONFIDENCE)
    parser.add_argument("--device", help="Optional Ultralytics device, e.g. 0 or cpu.")
    parser.add_argument("--camera-timeout-ms", type=float, default=DEFAULT_CAMERA_TIMEOUT_MS)
    parser.add_argument("--init-wait", type=float, default=DEFAULT_INIT_WAIT_S)
    parser.add_argument("--retry-delay", type=float, default=DEFAULT_RETRY_DELAY_S)
    parser.add_argument("--max-frames", type=int, default=0, help="0 means run until Q/ESC or signal.")
    parser.add_argument("--green-h-min", type=int, default=DEFAULT_GREEN_H_MIN)
    parser.add_argument("--green-h-max", type=int, default=DEFAULT_GREEN_H_MAX)
    parser.add_argument("--saturation-min", type=int, default=DEFAULT_SAT_MIN)
    parser.add_argument("--value-min", type=int, default=DEFAULT_VALUE_MIN)
    parser.add_argument("--min-contour-area-ratio", type=float, default=DEFAULT_MIN_CONTOUR_AREA_RATIO)
    parser.add_argument("--max-contour-area-ratio", type=float, default=DEFAULT_MAX_CONTOUR_AREA_RATIO)
    parser.add_argument("--min-solidity", type=float, default=DEFAULT_MIN_SOLIDITY)
    parser.add_argument("--min-aspect-ratio", type=float, default=DEFAULT_MIN_ASPECT_RATIO)
    parser.add_argument("--max-aspect-ratio", type=float, default=DEFAULT_MAX_ASPECT_RATIO)
    parser.add_argument("--min-reference-x-separation-ratio", type=float, default=DEFAULT_MIN_REFERENCE_X_SEPARATION_RATIO)
    parser.add_argument("--max-reference-vertical-slope", type=float, default=DEFAULT_MAX_REFERENCE_VERTICAL_SLOPE)
    display = parser.add_mutually_exclusive_group()
    display.add_argument("--display", dest="display", action="store_true")
    display.add_argument("--no-display", dest="display", action="store_false")
    parser.set_defaults(display=True)
    parser.add_argument("--window-name", default="G2 Vision 205 v2 - Dual Tray Rim References")
    parser.add_argument("--window-width", type=int, default=DEFAULT_WINDOW_WIDTH)
    parser.add_argument("--window-height", type=int, default=DEFAULT_WINDOW_HEIGHT)
    parser.add_argument("--report", type=Path)
    parser.add_argument("--jsonl", type=Path, help="Optional append-only per-frame result log.")
    parser.add_argument("--log-level", choices=("DEBUG", "INFO", "WARNING", "ERROR"), default="INFO")
    return parser


def validate_args(args: argparse.Namespace) -> None:
    if not 0.0 < args.confidence <= 1.0:
        raise ValueError("--confidence must be in (0,1]")
    if args.camera_timeout_ms <= 0 or args.init_wait < 0 or args.retry_delay < 0 or args.max_frames < 0:
        raise ValueError("Camera/wait/frame limits are invalid")
    if not 0 <= args.green_h_min < args.green_h_max <= 179:
        raise ValueError("Green HSV hue range must satisfy 0 <= min < max <= 179")
    if not 0 <= args.saturation_min <= 255 or not 0 <= args.value_min <= 255:
        raise ValueError("HSV saturation/value thresholds must be in [0,255]")
    if not 0 < args.min_contour_area_ratio < args.max_contour_area_ratio <= 1:
        raise ValueError("Contour area ratio limits are invalid")
    if not 0 < args.min_solidity <= 1:
        raise ValueError("--min-solidity must be in (0,1]")
    if not 1 <= args.min_aspect_ratio < args.max_aspect_ratio:
        raise ValueError("Aspect ratio limits are invalid")
    if not 0 < args.min_reference_x_separation_ratio < 1:
        raise ValueError("--min-reference-x-separation-ratio must be in (0,1)")
    if args.max_reference_vertical_slope <= 0:
        raise ValueError("--max-reference-vertical-slope must be positive")
    if args.window_width < 960 or args.window_height < 640:
        raise ValueError("Display must be at least 960x640")


def _synthetic_tray(angle_deg: float, size: Tuple[int, int]) -> Tuple[np.ndarray, Detection201Input]:
    frame = np.full((480, 640, 3), (35, 35, 35), dtype=np.uint8)
    rect = ((320.0, 240.0), (float(size[0]), float(size[1])), float(angle_deg))
    box = cv2.boxPoints(rect).astype(np.int32)
    cv2.fillConvexPoly(frame, box, (45, 175, 65))
    cv2.polylines(frame, [box], True, (30, 220, 60), 8, cv2.LINE_AA)
    x, y, w, h = cv2.boundingRect(box)
    detection = Detection201Input(True, (x, y, x + w, y + h), (x + w // 2, y + h // 2), 0.99, None)
    return frame, detection


def run_self_test() -> int:
    config = RimDetectorConfig()
    for angle in (-12.0, 0.0, 14.0):
        frame, detection = _synthetic_tray(angle, (220, 320))  # long axis is mostly vertical
        result, _contour, _mask = detect_rim_references(frame, detection, 123, config)
        if not result.geometry_valid:
            raise AssertionError(f"Expected valid vertical-long-edge tray at {angle} deg: {result.reject_reason}")
        if result.left_reference_px is None or result.right_reference_px is None:
            raise AssertionError("Valid result lacks references")
        if not result.left_reference_px[0] < result.right_reference_px[0]:
            raise AssertionError("References are not ordered left-to-right")
        if result.pixel_aspect_ratio is None or not 1.25 < result.pixel_aspect_ratio < 1.65:
            raise AssertionError(f"Unexpected aspect ratio: {result.pixel_aspect_ratio}")
    blank = np.zeros((480, 640, 3), dtype=np.uint8)
    missing = Detection201Input(False, None, None, None, "no_detection")
    result, _contour, _mask = detect_rim_references(blank, missing, 456, config)
    if result.geometry_valid or result.reject_reason != "no_detection":
        raise AssertionError("Missing tray must be rejected")
    print("SELF_TEST_PASS: 3 rotated trays accepted; missing tray rejected; left/right ordering verified")
    return 0


def main(argv: Optional[Iterable[str]] = None) -> int:
    args = build_parser().parse_args(list(argv) if argv is not None else sys.argv[1:])
    logging.basicConfig(
        level=getattr(logging, args.log_level),
        format="%(asctime)s %(levelname)s %(name)s: %(message)s",
        stream=sys.stderr,
    )
    validate_args(args)
    if args.self_test:
        return run_self_test()
    model_path = resolve_model_path(args.model)
    LOGGER.info("Model path=%s", model_path)
    model, class_id = load_tray_model(model_path)
    try:
        return run_live(args, model, class_id, model_path)
    finally:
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
        LOGGER.exception("205 v2 failed: %s", exc)
        raise SystemExit(1)
