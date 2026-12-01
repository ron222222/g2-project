#!/usr/bin/python3.10
# -*- coding: utf-8 -*-
"""201 - G2 tray YOLO detection (read-only, no robot motion).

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
import os
import signal
import socket
import struct
import sys
import time
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, Dict, Iterable, Mapping, Optional, Sequence, Tuple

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
PROGRAM = "201_g2_tray_yolo_detection_v1"
GDK_TARGET_VERSION = "4.1.5"
DEFAULT_CAMERA_TIMEOUT_MS = 1000.0
DEFAULT_CONFIDENCE = 0.50
DEFAULT_INIT_WAIT_S = 2.0
DEFAULT_RETRY_DELAY_S = 0.03
EXPECTED_CLASS_NAME = "tray"
DEFAULT_MODEL_RELATIVE = Path("models") / "tray" / "best.pt"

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
    """Draw stage-201 diagnostics without changing the input image."""

    canvas = frame.copy()
    if detection.detected and detection.bbox and detection.center_pixel:
        x1, y1, x2, y2 = detection.bbox
        u, v = detection.center_pixel
        cv2.rectangle(canvas, (x1, y1), (x2, y2), (0, 255, 0), 2)
        cv2.circle(canvas, (u, v), 4, (0, 0, 255), -1)
        label = f"{detection.class_name} {detection.confidence:.3f} ({u},{v})"
        cv2.putText(
            canvas,
            label,
            (x1, max(20, y1 - 8)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (0, 255, 0),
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
    cv2.putText(
        canvas,
        "201 READ-ONLY / NO MOTION",
        (15, canvas.shape[0] - 15),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.6,
        (0, 255, 255),
        2,
        cv2.LINE_AA,
    )
    return canvas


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
    result = _predict(model, frame, args.confidence, args.device)
    detection = select_best_detection(
        result,
        frame.shape,
        class_id,
        args.expected_class,
        timestamp_ns,
        source=f"offline:{image_path.name}",
    )
    sink.write(detection)
    annotated = annotate_frame(frame, detection)
    if args.save_annotated:
        output = Path(args.save_annotated).expanduser().resolve()
        output.parent.mkdir(parents=True, exist_ok=True)
        if not cv2.imwrite(str(output), annotated):
            raise RuntimeError(f"Failed to write annotated image: {output}")
        LOGGER.info("Annotated image saved to %s", output)
    if args.display:
        cv2.imshow(args.window_name, annotated)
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
            yolo_result = _predict(model, frame, args.confidence, args.device)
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

            if args.display:
                cv2.imshow(args.window_name, annotate_frame(frame, detection))
                key = cv2.waitKey(1) & 0xFF
                if key in (27, ord("q")):
                    break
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


def main(argv: Optional[Iterable[str]] = None) -> int:
    args = build_parser().parse_args(list(argv) if argv is not None else None)
    logging.basicConfig(
        level=getattr(logging, args.log_level),
        format="%(asctime)s %(levelname)s %(name)s: %(message)s",
        stream=sys.stderr,
    )
    validate_args(args)
    model_path = resolve_model_path(args.model)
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
