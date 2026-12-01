#!/usr/bin/python3.10
# -*- coding: utf-8 -*-
"""201 v2 - G2 tray YOLO detection (read-only, no robot motion).

Pipeline:
    G2 Head Color -> BGR frame -> YOLO tray detection -> JSONL / optional UI

This program intentionally does NOT create a Robot, TF, Depth, chassis, arm,
waist, gripper, or O10 object.  It cannot issue motion commands.  Its boundary
is the 201 detection result: bbox, center_pixel, confidence, class, timestamp.

Runtime baseline:
    ROS 2 Humble
    /usr/bin/python3.10
    agibot_gdk 4.1.5

Default PyCharm workflow
------------------------
Run this file directly with no Script parameters.  The program restarts itself
once with the verified GDK 4.1.5 runtime, opens Head Color, loads the published
``models/tray/best.pt``, and displays live tray bbox/confidence results.

``--model`` or ``G2_TRAY_MODEL_PATH`` may override the published model only for
controlled testing.  The model must contain exactly one class named "tray"
unless ``--allow-extra-classes`` is explicitly used for a migration.

The GDK bootstrap is copied from the 200 v2 implementation that was verified on
the workstation.  It puts the approved GDK binding ahead of the legacy
``~/.local`` binding and verifies the imported package path, requires exactly
one local ``10.42.1.*`` address, and sets the verified AORTA environment before
importing any native GDK/OpenCV component.  The user-site directory remains
available after the approved GDK path so the installed Ultralytics stack can be
used without allowing the legacy GDK package to win module resolution.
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
SKIP_BOOTSTRAP_ENV = "G2_201_SKIP_GDK_BOOTSTRAP"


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

LOGGER = logging.getLogger("g2_vision_201")
PROGRAM = "201_g2_tray_yolo_detection_v2"
GDK_TARGET_VERSION = "4.1.5"
DEFAULT_CAMERA_TIMEOUT_MS = 1000.0
DEFAULT_CONFIDENCE = 0.50
DEFAULT_INIT_WAIT_S = 2.0
DEFAULT_RETRY_DELAY_S = 0.03
EXPECTED_CLASS_NAME = "tray"
DEFAULT_MODEL_RELATIVE = Path("models") / "tray" / "best.pt"
DEFAULT_WINDOW_WIDTH = 1600
DEFAULT_WINDOW_HEIGHT = 900
DEFAULT_PANEL_WIDTH = 470
DEFAULT_SCREENSHOT_RELATIVE = Path("artifacts") / "201_live_screenshots"

_STOP_REQUESTED = False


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


@dataclass(frozen=True)
class Detection201:
    """Stable output contract for one frame of stage 201."""

    detected: bool
    bbox: Optional[Tuple[int, int, int, int]]
    center_pixel: Optional[Tuple[int, int]]
    confidence: Optional[float]
    class_id: Optional[int]
    class_name: Optional[str]
    frame_timestamp: float
    frame_timestamp_ns: int
    image_width: int
    image_height: int
    source: str = "g2_head_color"
    stage: int = 201
    reject_reason: Optional[str] = None

    def to_json(self) -> str:
        return json.dumps(asdict(self), ensure_ascii=False, separators=(",", ":"))


@dataclass(frozen=True)
class DisplayTelemetry:
    """Live-only diagnostics used by the 27-inch operator dashboard."""

    processed_frames: int
    detected_frames: int
    detection_rate: float
    detection_streak: int
    miss_streak: int
    fps: float
    inference_ms: float
    frame_age_ms: Optional[float]
    center_jitter_px: Optional[float]
    uptime_s: float


class LiveTelemetry:
    """Track smoothed performance and detection stability without changing output."""

    def __init__(self, history: int = 30) -> None:
        self._started = time.perf_counter()
        self._last_frame_at: Optional[float] = None
        self._frame_intervals: Deque[float] = deque(maxlen=max(2, history))
        self._inference_times: Deque[float] = deque(maxlen=max(2, history))
        self._center_steps: Deque[float] = deque(maxlen=max(2, history))
        self._last_center: Optional[Tuple[int, int]] = None
        self._processed = 0
        self._detected = 0
        self._detection_streak = 0
        self._miss_streak = 0

    def update(self, detection: Detection201, inference_ms: float) -> DisplayTelemetry:
        now = time.perf_counter()
        if self._last_frame_at is not None:
            interval = now - self._last_frame_at
            if interval > 0:
                self._frame_intervals.append(interval)
        self._last_frame_at = now
        self._inference_times.append(max(0.0, float(inference_ms)))
        self._processed += 1

        if detection.detected:
            self._detected += 1
            self._detection_streak += 1
            self._miss_streak = 0
            if detection.center_pixel is not None and self._last_center is not None:
                du = detection.center_pixel[0] - self._last_center[0]
                dv = detection.center_pixel[1] - self._last_center[1]
                self._center_steps.append(math.hypot(du, dv))
            self._last_center = detection.center_pixel
        else:
            self._detection_streak = 0
            self._miss_streak += 1
            self._last_center = None

        fps = 0.0
        if self._frame_intervals:
            mean_interval = sum(self._frame_intervals) / len(self._frame_intervals)
            if mean_interval > 0:
                fps = 1.0 / mean_interval

        frame_age_ms: Optional[float] = None
        age = (time.time_ns() - detection.frame_timestamp_ns) / 1_000_000.0
        if 0.0 <= age <= 60_000.0:
            frame_age_ms = age

        return DisplayTelemetry(
            processed_frames=self._processed,
            detected_frames=self._detected,
            detection_rate=self._detected / self._processed,
            detection_streak=self._detection_streak,
            miss_streak=self._miss_streak,
            fps=fps,
            inference_ms=sum(self._inference_times) / len(self._inference_times),
            frame_age_ms=frame_age_ms,
            center_jitter_px=(
                sum(self._center_steps) / len(self._center_steps)
                if self._center_steps
                else None
            ),
            uptime_s=now - self._started,
        )


def _signal_handler(signum: int, _frame: Any) -> None:
    global _STOP_REQUESTED
    _STOP_REQUESTED = True
    LOGGER.info("Stop requested by signal %s", signum)


def _enum_text(value: Any) -> str:
    """Return a comparison-friendly name for a Python enum or string."""

    name = getattr(value, "name", None)
    return str(name if name is not None else value).upper()


def decode_gdk_color(image: Any) -> np.ndarray:
    """Decode a GDK 4.1.5 Image object into an OpenCV BGR uint8 image.

    Supported inputs are JPEG/PNG and uncompressed GRAY/RGB/BGR/RGBA/BGRA.
    Unsupported YUV/Bayer formats are rejected instead of silently producing
    incorrect colors.
    """

    if image is None:
        raise ValueError("GDK returned no image")

    width = int(getattr(image, "width", 0))
    height = int(getattr(image, "height", 0))
    if width <= 0 or height <= 0:
        raise ValueError(f"Invalid GDK image size: {width}x{height}")

    encoding = _enum_text(getattr(image, "encoding", ""))
    color_format = _enum_text(getattr(image, "color_format", ""))
    data = np.asarray(getattr(image, "data", None))
    if data.size == 0:
        raise ValueError("GDK image data is empty")

    if "JPEG" in encoding or "JPG" in encoding or "PNG" in encoding:
        decoded = cv2.imdecode(np.asarray(data, dtype=np.uint8).reshape(-1), cv2.IMREAD_COLOR)
        if decoded is None:
            raise ValueError(f"OpenCV failed to decode compressed GDK image ({encoding})")
        return decoded

    unsupported = ("YUV", "NV12", "NV21", "BAYER")
    if any(token in color_format for token in unsupported):
        raise ValueError(f"Unsupported uncompressed GDK color format: {color_format}")

    channels = 4 if "RGBA" in color_format or "BGRA" in color_format else 3
    if "GRAY" in color_format:
        channels = 1

    if data.ndim == 1:
        expected = width * height * channels
        if data.size != expected:
            # Some GDK builds expose a compressed payload without a reliable
            # encoding enum. A decode attempt is safe and read-only.
            decoded = cv2.imdecode(np.asarray(data, dtype=np.uint8), cv2.IMREAD_COLOR)
            if decoded is None:
                raise ValueError(
                    "GDK image byte count does not match metadata and is not decodable: "
                    f"bytes={data.size}, expected={expected}, format={color_format}"
                )
            return decoded
        shape = (height, width) if channels == 1 else (height, width, channels)
        data = data.reshape(shape)

    data = data.astype(np.uint8, copy=False)
    if data.ndim == 2:
        return cv2.cvtColor(data, cv2.COLOR_GRAY2BGR)
    if data.ndim != 3:
        raise ValueError(f"Unsupported GDK image array shape: {data.shape}")
    if data.shape[0] != height or data.shape[1] != width:
        raise ValueError(
            f"GDK metadata/array shape mismatch: metadata={width}x{height}, array={data.shape}"
        )

    if "RGBA" in color_format:
        return cv2.cvtColor(data, cv2.COLOR_RGBA2BGR)
    if "BGRA" in color_format:
        return cv2.cvtColor(data, cv2.COLOR_BGRA2BGR)
    if "RGB" in color_format and "BGR" not in color_format:
        return cv2.cvtColor(data, cv2.COLOR_RGB2BGR)
    if "BGR" in color_format or not color_format:
        return data
    raise ValueError(f"Unsupported GDK color format: {color_format}")


def normalize_class_names(names: Any) -> Dict[int, str]:
    """Normalize Ultralytics class metadata to {class_id: class_name}."""

    if isinstance(names, Mapping):
        return {int(key): str(value) for key, value in names.items()}
    if isinstance(names, Sequence) and not isinstance(names, (str, bytes, bytearray)):
        return {index: str(value) for index, value in enumerate(names)}
    raise ValueError(f"Unsupported YOLO class metadata: {type(names).__name__}")


def validate_model_classes(
    names: Mapping[int, str], expected_class: str, allow_extra_classes: bool
) -> int:
    """Validate and return the class id used by this stage."""

    exact = [class_id for class_id, name in names.items() if name == expected_class]
    if not exact:
        raise RuntimeError(
            f"YOLO model has no exact class {expected_class!r}; classes={dict(names)!r}"
        )
    if len(exact) != 1:
        raise RuntimeError(
            f"YOLO model contains duplicate {expected_class!r} labels; classes={dict(names)!r}"
        )
    if not allow_extra_classes and len(names) != 1:
        raise RuntimeError(
            "201 v1 requires a one-class tray model; "
            f"classes={dict(names)!r}. Use --allow-extra-classes only for controlled migration."
        )
    return exact[0]


def select_best_detection(
    result: Any,
    frame_shape: Sequence[int],
    expected_class_id: int,
    expected_class_name: str,
    frame_timestamp_ns: int,
    source: str,
) -> Detection201:
    """Select the highest-confidence tray box from one Ultralytics result."""

    height, width = int(frame_shape[0]), int(frame_shape[1])
    timestamp_ns = int(frame_timestamp_ns)
    timestamp_s = timestamp_ns / 1_000_000_000.0
    boxes = getattr(result, "boxes", None)
    if boxes is None or len(boxes) == 0:
        return Detection201(
            detected=False,
            bbox=None,
            center_pixel=None,
            confidence=None,
            class_id=None,
            class_name=None,
            frame_timestamp=timestamp_s,
            frame_timestamp_ns=timestamp_ns,
            image_width=width,
            image_height=height,
            source=source,
            reject_reason="no_detection",
        )

    candidates = []
    for box in boxes:
        class_id = int(float(box.cls[0]))
        if class_id != expected_class_id:
            continue
        confidence = float(box.conf[0])
        coords = [float(value) for value in box.xyxy[0].tolist()]
        candidates.append((confidence, coords))

    if not candidates:
        return Detection201(
            detected=False,
            bbox=None,
            center_pixel=None,
            confidence=None,
            class_id=None,
            class_name=None,
            frame_timestamp=timestamp_s,
            frame_timestamp_ns=timestamp_ns,
            image_width=width,
            image_height=height,
            source=source,
            reject_reason="no_tray_class",
        )

    confidence, coords = max(candidates, key=lambda item: item[0])
    x1 = max(0, min(width - 1, int(round(coords[0]))))
    y1 = max(0, min(height - 1, int(round(coords[1]))))
    x2 = max(0, min(width - 1, int(round(coords[2]))))
    y2 = max(0, min(height - 1, int(round(coords[3]))))
    if x2 <= x1 or y2 <= y1:
        return Detection201(
            detected=False,
            bbox=None,
            center_pixel=None,
            confidence=None,
            class_id=None,
            class_name=None,
            frame_timestamp=timestamp_s,
            frame_timestamp_ns=timestamp_ns,
            image_width=width,
            image_height=height,
            source=source,
            reject_reason="invalid_bbox",
        )

    center = ((x1 + x2) // 2, (y1 + y2) // 2)
    return Detection201(
        detected=True,
        bbox=(x1, y1, x2, y2),
        center_pixel=center,
        confidence=confidence,
        class_id=expected_class_id,
        class_name=expected_class_name,
        frame_timestamp=timestamp_s,
        frame_timestamp_ns=timestamp_ns,
        image_width=width,
        image_height=height,
        source=source,
    )


def annotate_frame(frame: np.ndarray, detection: Detection201) -> np.ndarray:
    """Draw the detection directly on a copy of the source image."""

    canvas = frame.copy()
    height, width = canvas.shape[:2]
    cv2.line(canvas, (width // 2 - 12, height // 2), (width // 2 + 12, height // 2), (255, 180, 0), 1)
    cv2.line(canvas, (width // 2, height // 2 - 12), (width // 2, height // 2 + 12), (255, 180, 0), 1)
    if detection.detected and detection.bbox and detection.center_pixel:
        x1, y1, x2, y2 = detection.bbox
        u, v = detection.center_pixel
        line_width = max(2, int(round(min(width, height) / 240.0)))
        cv2.rectangle(canvas, (x1, y1), (x2, y2), (40, 255, 40), line_width)
        cv2.circle(canvas, (u, v), max(4, line_width + 2), (0, 0, 255), -1)
        cv2.line(canvas, (max(0, u - 16), v), (min(width - 1, u + 16), v), (0, 0, 255), 1)
        cv2.line(canvas, (u, max(0, v - 16)), (u, min(height - 1, v + 16)), (0, 0, 255), 1)
        label = f"{detection.class_name} {detection.confidence:.3f} ({u},{v})"
        (text_width, text_height), baseline = cv2.getTextSize(
            label, cv2.FONT_HERSHEY_SIMPLEX, 0.68, 2
        )
        text_y = max(text_height + 8, y1 - 8)
        cv2.rectangle(
            canvas,
            (x1, max(0, text_y - text_height - 7)),
            (min(width - 1, x1 + text_width + 10), min(height - 1, text_y + baseline + 4)),
            (0, 95, 0),
            -1,
        )
        cv2.putText(
            canvas,
            label,
            (x1 + 5, text_y),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.68,
            (235, 255, 235),
            2,
            cv2.LINE_AA,
        )
    else:
        cv2.putText(
            canvas,
            f"tray: NO DETECTION ({detection.reject_reason})",
            (15, 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (0, 0, 255),
            2,
            cv2.LINE_AA,
        )
    return canvas


def _fit_image(image: np.ndarray, target_width: int, target_height: int) -> np.ndarray:
    """Letterbox an image into the requested area while preserving aspect ratio."""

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


def _put_panel_text(
    canvas: np.ndarray,
    text: str,
    x: int,
    y: int,
    color: Tuple[int, int, int] = (225, 230, 235),
    scale: float = 0.58,
    thickness: int = 1,
) -> int:
    cv2.putText(
        canvas,
        text,
        (x, y),
        cv2.FONT_HERSHEY_SIMPLEX,
        scale,
        color,
        thickness,
        cv2.LINE_AA,
    )
    return y + 27


def _format_optional(value: Optional[float], digits: int = 1, suffix: str = "") -> str:
    return "--" if value is None else f"{value:.{digits}f}{suffix}"


def render_dashboard(
    frame: np.ndarray,
    detection: Detection201,
    telemetry: DisplayTelemetry,
    window_width: int,
    window_height: int,
    panel_width: int,
    confidence_threshold: float,
    model_path: Path,
    device: Optional[str],
) -> np.ndarray:
    """Build a large operator dashboard suitable for a 27-inch monitor."""

    width = max(1000, int(window_width))
    height = max(650, int(window_height))
    side_width = min(max(380, int(panel_width)), width // 2)
    header_height = 68
    footer_height = 54
    image_width = width - side_width
    image_height = height - header_height - footer_height
    canvas = np.full((height, width, 3), (24, 27, 32), dtype=np.uint8)

    status_color = (55, 220, 80) if detection.detected else (65, 80, 240)
    status_text = "DETECTED" if detection.detected else "NO DETECTION"
    cv2.rectangle(canvas, (0, 0), (width, header_height), (34, 39, 47), -1)
    cv2.putText(
        canvas,
        "G2 VISION 201  |  TRAY YOLO  |  LIVE",
        (22, 43),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.92,
        (242, 245, 248),
        2,
        cv2.LINE_AA,
    )
    cv2.putText(
        canvas,
        status_text,
        (width - side_width + 24, 43),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.9,
        status_color,
        2,
        cv2.LINE_AA,
    )
    timestamp_text = datetime.now().astimezone().strftime("%Y-%m-%d %H:%M:%S %Z")
    cv2.putText(
        canvas,
        timestamp_text,
        (max(620, width - side_width - 345), 42),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.52,
        (170, 180, 192),
        1,
        cv2.LINE_AA,
    )

    annotated = annotate_frame(frame, detection)
    image_area = _fit_image(annotated, image_width, image_height)
    canvas[header_height : header_height + image_height, :image_width] = image_area
    cv2.rectangle(
        canvas,
        (image_width, header_height),
        (width - 1, height - footer_height - 1),
        (31, 35, 42),
        -1,
    )
    cv2.line(canvas, (image_width, 0), (image_width, height), (75, 82, 93), 1)

    x = image_width + 24
    y = header_height + 32
    section_color = (255, 195, 70)
    value_color = (230, 235, 240)
    dim_color = (165, 176, 188)

    y = _put_panel_text(canvas, "DETECTION", x, y, section_color, 0.66, 2)
    confidence_text = _format_optional(detection.confidence, 4)
    y = _put_panel_text(canvas, f"Class          : {detection.class_name or '--'}", x, y, value_color)
    y = _put_panel_text(canvas, f"Confidence     : {confidence_text}", x, y, status_color, 0.62, 2)
    y = _put_panel_text(canvas, f"Threshold      : {confidence_threshold:.2f}", x, y, dim_color)
    y = _put_panel_text(canvas, f"Center (u,v)   : {detection.center_pixel or '--'}", x, y, value_color)
    y = _put_panel_text(canvas, f"BBox xyxy      : {detection.bbox or '--'}", x, y, value_color, 0.52)
    if detection.bbox:
        x1, y1, x2, y2 = detection.bbox
        box_width, box_height = x2 - x1, y2 - y1
        area_pct = 100.0 * box_width * box_height / max(1, detection.image_width * detection.image_height)
        y = _put_panel_text(canvas, f"BBox size      : {box_width} x {box_height} px", x, y, dim_color)
        y = _put_panel_text(canvas, f"Frame coverage : {area_pct:.1f}%", x, y, dim_color)
        if detection.center_pixel:
            du = detection.center_pixel[0] - detection.image_width // 2
            dv = detection.center_pixel[1] - detection.image_height // 2
            y = _put_panel_text(canvas, f"Center offset  : du={du:+d}, dv={dv:+d}", x, y, dim_color)
    else:
        y = _put_panel_text(canvas, f"Reject reason  : {detection.reject_reason or '--'}", x, y, status_color)

    y += 12
    y = _put_panel_text(canvas, "PERFORMANCE / STABILITY", x, y, section_color, 0.66, 2)
    y = _put_panel_text(canvas, f"Processing FPS : {telemetry.fps:.1f}", x, y, value_color)
    y = _put_panel_text(canvas, f"YOLO inference : {telemetry.inference_ms:.1f} ms", x, y, value_color)
    y = _put_panel_text(
        canvas,
        f"Frame age      : {_format_optional(telemetry.frame_age_ms, 1, ' ms')}",
        x,
        y,
        dim_color,
    )
    y = _put_panel_text(canvas, f"Frames         : {telemetry.processed_frames}", x, y, dim_color)
    y = _put_panel_text(canvas, f"Detection rate : {telemetry.detection_rate * 100.0:.1f}%", x, y, dim_color)
    streak = telemetry.detection_streak if detection.detected else telemetry.miss_streak
    y = _put_panel_text(canvas, f"Current streak : {streak} {status_text.lower()}", x, y, dim_color)
    y = _put_panel_text(
        canvas,
        f"Center jitter  : {_format_optional(telemetry.center_jitter_px, 2, ' px')}",
        x,
        y,
        dim_color,
    )
    y = _put_panel_text(canvas, f"Uptime         : {telemetry.uptime_s:.1f} s", x, y, dim_color)

    y += 12
    y = _put_panel_text(canvas, "RUNTIME", x, y, section_color, 0.66, 2)
    y = _put_panel_text(
        canvas,
        f"Source         : {detection.source}",
        x,
        y,
        value_color,
    )
    y = _put_panel_text(
        canvas,
        f"Input          : {detection.image_width} x {detection.image_height}",
        x,
        y,
        value_color,
    )
    y = _put_panel_text(canvas, f"Model          : {model_path.name}", x, y, value_color)
    y = _put_panel_text(canvas, f"Device         : {device or 'Ultralytics auto'}", x, y, dim_color)
    y = _put_panel_text(canvas, f"GDK            : {GDK_TARGET_VERSION}", x, y, dim_color)

    controls_y = max(y + 10, height - footer_height - 112)
    _put_panel_text(canvas, "KEYS", x, controls_y, section_color, 0.62, 2)
    _put_panel_text(canvas, "Q / ESC quit   F fullscreen   S screenshot", x, controls_y + 27, dim_color, 0.46)

    footer_top = height - footer_height
    cv2.rectangle(canvas, (0, footer_top), (width, height), (12, 15, 18), -1)
    cv2.putText(
        canvas,
        "201 READ-ONLY VISION  |  NO ROBOT / TF / DEPTH / ARM / O10 / BASE / HEAD MOTION",
        (24, footer_top + 35),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.68,
        (0, 230, 255),
        2,
        cv2.LINE_AA,
    )
    return canvas


def configure_display_window(args: argparse.Namespace) -> None:
    """Create a large, resizable window without the space-consuming Qt toolbar."""

    flags = cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO
    flags |= getattr(cv2, "WINDOW_GUI_NORMAL", 0)
    cv2.namedWindow(args.window_name, flags)
    cv2.resizeWindow(args.window_name, args.window_width, args.window_height)
    cv2.moveWindow(args.window_name, 20, 20)
    if args.fullscreen:
        cv2.setWindowProperty(args.window_name, cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_FULLSCREEN)


def toggle_fullscreen(window_name: str, enabled: bool) -> bool:
    new_value = not enabled
    mode = cv2.WINDOW_FULLSCREEN if new_value else cv2.WINDOW_NORMAL
    cv2.setWindowProperty(window_name, cv2.WND_PROP_FULLSCREEN, mode)
    return new_value


class JsonlSink:
    """Write detections to stdout and, optionally, an append-only JSONL file."""

    def __init__(self, path: Optional[Path]) -> None:
        self._handle = None
        if path is not None:
            path.parent.mkdir(parents=True, exist_ok=True)
            self._handle = path.open("a", encoding="utf-8", buffering=1)

    def write(self, detection: Detection201) -> None:
        line = detection.to_json()
        print(line, flush=True)
        if self._handle is not None:
            self._handle.write(line + "\n")

    def close(self) -> None:
        if self._handle is not None:
            self._handle.close()
            self._handle = None


def resolve_model_path(cli_value: Optional[str]) -> Path:
    """Resolve CLI/env override, otherwise use the published 201 model."""

    raw = cli_value or os.environ.get("G2_TRAY_MODEL_PATH")
    path = (
        Path(raw).expanduser().resolve()
        if raw
        else (Path(__file__).resolve().parent / DEFAULT_MODEL_RELATIVE).resolve()
    )
    if not path.is_file():
        source = "--model/G2_TRAY_MODEL_PATH override" if raw else "published default"
        raise RuntimeError(f"Tray model file does not exist ({source}): {path}")
    return path


def load_yolo(model_path: Path) -> Any:
    """Load Ultralytics lazily so --help and static tests remain usable."""

    try:
        from ultralytics import YOLO
    except ImportError as exc:
        raise RuntimeError("ultralytics is not installed in /usr/bin/python3.10") from exc
    return YOLO(str(model_path))


def _predict(model: Any, frame: np.ndarray, confidence: float, device: Optional[str]) -> Any:
    kwargs: Dict[str, Any] = {"conf": confidence, "verbose": False}
    if device:
        kwargs["device"] = device
    results = model.predict(frame, **kwargs)
    if not results:
        raise RuntimeError("YOLO returned no result object")
    return results[0]


def run_image_mode(args: argparse.Namespace, model: Any, class_id: int, sink: JsonlSink) -> int:
    """Offline validation mode; no GDK import or hardware access."""

    image_path = Path(args.image).expanduser().resolve()
    frame = cv2.imread(str(image_path), cv2.IMREAD_COLOR)
    if frame is None:
        raise RuntimeError(f"Unable to read image: {image_path}")
    timestamp_ns = time.time_ns()
    inference_started = time.perf_counter()
    result = _predict(model, frame, args.confidence, args.device)
    inference_ms = (time.perf_counter() - inference_started) * 1000.0
    detection = select_best_detection(
        result,
        frame.shape,
        class_id,
        args.expected_class,
        timestamp_ns,
        source=f"offline:{image_path.name}",
    )
    sink.write(detection)
    telemetry = LiveTelemetry().update(detection, inference_ms)
    dashboard = render_dashboard(
        frame,
        detection,
        telemetry,
        args.window_width,
        args.window_height,
        args.panel_width,
        args.confidence,
        Path(args.resolved_model_path),
        args.device,
    )
    if args.save_annotated:
        output = Path(args.save_annotated).expanduser().resolve()
        output.parent.mkdir(parents=True, exist_ok=True)
        if not cv2.imwrite(str(output), dashboard):
            raise RuntimeError(f"Failed to write annotated image: {output}")
        LOGGER.info("Annotated image saved to %s", output)
    if args.display:
        configure_display_window(args)
        cv2.imshow(args.window_name, dashboard)
        cv2.waitKey(0)
    return 0 if detection.detected else 2


def run_head_camera_mode(
    args: argparse.Namespace, model: Any, class_id: int, sink: JsonlSink
) -> int:
    """Run read-only G2 Head Color acquisition and tray detection."""

    agibot_gdk, module_file = import_current_gdk()
    LOGGER.info("GDK runtime=%s", json.dumps(runtime_diagnostics(module_file), ensure_ascii=False))

    initialized = False
    camera = None
    processed = 0
    last_timestamp_ns: Optional[int] = None
    telemetry_tracker = LiveTelemetry()
    fullscreen = bool(args.fullscreen)
    screenshot_dir = Path(args.screenshot_dir).expanduser().resolve()
    try:
        result = agibot_gdk.gdk_init()
        if result != agibot_gdk.GDKRes.kSuccess:
            raise RuntimeError(f"GDK initialization failed: {result!r}")
        initialized = True
        camera = agibot_gdk.Camera([agibot_gdk.CameraType.kHeadColor])
        time.sleep(args.init_wait)
        LOGGER.info(
            "GDK target=%s; source=kHeadColor; read-only=True; motion_objects_created=False",
            GDK_TARGET_VERSION,
        )
        if args.display:
            configure_display_window(args)
            LOGGER.info(
                "Operator dashboard=%dx%d panel=%d; keys: Q/ESC quit, F fullscreen, S screenshot",
                args.window_width,
                args.window_height,
                args.panel_width,
            )

        while not _STOP_REQUESTED:
            image = camera.get_latest_image(
                agibot_gdk.CameraType.kHeadColor, float(args.camera_timeout_ms)
            )
            if image is None:
                LOGGER.warning("No Head Color image received; retrying")
                time.sleep(args.retry_delay)
                continue

            timestamp_ns = int(getattr(image, "timestamp_ns", 0))
            if timestamp_ns <= 0:
                timestamp_ns = time.time_ns()
                LOGGER.warning("GDK image has no valid timestamp_ns; using host time")
            if timestamp_ns == last_timestamp_ns:
                time.sleep(args.retry_delay)
                continue
            last_timestamp_ns = timestamp_ns

            frame = decode_gdk_color(image)
            inference_started = time.perf_counter()
            yolo_result = _predict(model, frame, args.confidence, args.device)
            inference_ms = (time.perf_counter() - inference_started) * 1000.0
            detection = select_best_detection(
                yolo_result,
                frame.shape,
                class_id,
                args.expected_class,
                timestamp_ns,
                source="g2_head_color",
            )
            sink.write(detection)
            processed += 1
            telemetry = telemetry_tracker.update(detection, inference_ms)

            if args.display:
                dashboard = render_dashboard(
                    frame,
                    detection,
                    telemetry,
                    args.window_width,
                    args.window_height,
                    args.panel_width,
                    args.confidence,
                    Path(args.resolved_model_path),
                    args.device,
                )
                cv2.imshow(args.window_name, dashboard)
                key = cv2.waitKey(1) & 0xFF
                if key in (27, ord("q")):
                    break
                if key == ord("f"):
                    fullscreen = toggle_fullscreen(args.window_name, fullscreen)
                if key == ord("s"):
                    screenshot_dir.mkdir(parents=True, exist_ok=True)
                    screenshot_path = screenshot_dir / datetime.now().strftime(
                        "201_tray_%Y%m%d_%H%M%S_%f.jpg"
                    )
                    if cv2.imwrite(str(screenshot_path), dashboard):
                        LOGGER.info("Dashboard screenshot saved to %s", screenshot_path)
                    else:
                        LOGGER.warning("Failed to save dashboard screenshot to %s", screenshot_path)
            if args.max_frames > 0 and processed >= args.max_frames:
                break

        return 0
    finally:
        if camera is not None:
            try:
                camera.close_camera()
            except Exception as exc:  # cleanup must not hide the primary error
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
        description="201 G2 tray YOLO detection (Head RGB, read-only, no motion)."
    )
    parser.add_argument(
        "--model",
        help=(
            "Optional tray YOLO .pt override. Default: models/tray/best.pt beside this "
            "program; G2_TRAY_MODEL_PATH is also supported."
        ),
    )
    parser.add_argument(
        "--image",
        help="Offline image mode. If omitted, read G2 kHeadColor via GDK 4.1.5.",
    )
    parser.add_argument("--confidence", type=float, default=DEFAULT_CONFIDENCE)
    parser.add_argument("--expected-class", default=EXPECTED_CLASS_NAME)
    parser.add_argument(
        "--allow-extra-classes",
        action="store_true",
        help="Allow a multi-class migration model but still output only the tray class.",
    )
    parser.add_argument("--device", help="Optional Ultralytics device, e.g. 0 or cpu.")
    display_group = parser.add_mutually_exclusive_group()
    display_group.add_argument(
        "--display",
        dest="display",
        action="store_true",
        help="Show the OpenCV preview (default for live Head Color mode).",
    )
    display_group.add_argument(
        "--no-display",
        dest="display",
        action="store_false",
        help="Disable the OpenCV preview for headless operation.",
    )
    parser.set_defaults(display=None)
    parser.add_argument("--window-name", default="G2 Vision 201 - Tray YOLO")
    parser.add_argument(
        "--window-width",
        type=int,
        default=DEFAULT_WINDOW_WIDTH,
        help=f"Dashboard width in pixels (default: {DEFAULT_WINDOW_WIDTH}).",
    )
    parser.add_argument(
        "--window-height",
        type=int,
        default=DEFAULT_WINDOW_HEIGHT,
        help=f"Dashboard height in pixels (default: {DEFAULT_WINDOW_HEIGHT}).",
    )
    parser.add_argument(
        "--panel-width",
        type=int,
        default=DEFAULT_PANEL_WIDTH,
        help=f"Right-side diagnostics panel width (default: {DEFAULT_PANEL_WIDTH}).",
    )
    parser.add_argument(
        "--fullscreen",
        action="store_true",
        help="Start the dashboard in fullscreen; press F to toggle while running.",
    )
    parser.add_argument(
        "--screenshot-dir",
        help="Directory used by the S hotkey. Default: PROJECT_ROOT/artifacts/201_live_screenshots.",
    )
    parser.add_argument("--jsonl", type=Path, help="Optional append-only detection log.")
    parser.add_argument(
        "--save-annotated",
        help="Offline mode only: save one annotated image to this path.",
    )
    parser.add_argument("--max-frames", type=int, default=0, help="0 means run until stopped.")
    parser.add_argument("--camera-timeout-ms", type=float, default=DEFAULT_CAMERA_TIMEOUT_MS)
    parser.add_argument("--init-wait", type=float, default=DEFAULT_INIT_WAIT_S)
    parser.add_argument("--retry-delay", type=float, default=DEFAULT_RETRY_DELAY_S)
    parser.add_argument("--log-level", choices=("DEBUG", "INFO", "WARNING", "ERROR"), default="INFO")
    return parser


def validate_args(args: argparse.Namespace) -> None:
    if args.display is None:
        args.display = not bool(args.image)
    if not 0.0 < args.confidence <= 1.0:
        raise ValueError("--confidence must be in (0, 1]")
    if args.max_frames < 0:
        raise ValueError("--max-frames cannot be negative")
    if args.camera_timeout_ms <= 0 or args.init_wait < 0 or args.retry_delay < 0:
        raise ValueError("Camera timeout must be positive; wait/delay values cannot be negative")
    if args.save_annotated and not args.image:
        raise ValueError("--save-annotated is available only with --image")
    if args.window_width < 1000 or args.window_height < 650:
        raise ValueError("Dashboard requires --window-width >= 1000 and --window-height >= 650")
    if args.panel_width < 380 or args.panel_width > args.window_width // 2:
        raise ValueError("--panel-width must be >= 380 and no more than half the window width")
    if not args.screenshot_dir:
        args.screenshot_dir = str(
            (Path(__file__).resolve().parents[3] / DEFAULT_SCREENSHOT_RELATIVE).resolve()
        )


def main(argv: Optional[Iterable[str]] = None) -> int:
    args = build_parser().parse_args(list(argv) if argv is not None else None)
    logging.basicConfig(
        level=getattr(logging, args.log_level),
        format="%(asctime)s %(levelname)s %(name)s: %(message)s",
        stream=sys.stderr,
    )
    validate_args(args)
    model_path = resolve_model_path(args.model)
    args.resolved_model_path = str(model_path)
    LOGGER.info("Program=%s", PROGRAM)
    LOGGER.info("Model path=%s", model_path)
    LOGGER.info("Safety boundary=READ_ONLY; NO ROBOT/TF/DEPTH/MOTION OBJECTS")

    model = load_yolo(model_path)
    names = normalize_class_names(getattr(model, "names", None))
    class_id = validate_model_classes(names, args.expected_class, args.allow_extra_classes)
    LOGGER.info("Model classes=%s; selected class id=%d name=%s", names, class_id, args.expected_class)

    sink = JsonlSink(args.jsonl.resolve() if args.jsonl else None)
    try:
        if args.image:
            return run_image_mode(args, model, class_id, sink)
        return run_head_camera_mode(args, model, class_id, sink)
    finally:
        sink.close()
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
        LOGGER.exception("201 failed: %s", exc)
        raise SystemExit(1)
