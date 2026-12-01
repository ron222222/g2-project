#!/usr/bin/python3.10
# -*- coding: utf-8 -*-
"""200 v2 - G2 tray dataset capture (read-only; no robot motion).

Purpose
-------
Capture original G2 Head Color frames for a one-class ``tray`` YOLO dataset.
The program creates only a GDK Camera object. It does not create Robot, TF,
Depth, chassis, arm, waist, gripper, or OmniHand objects and cannot send motion
commands.

Default PyCharm workflow (no arguments required)
-------------------------------------------------
    S       save the current frame as tray_XXXXXX.jpg
    B       save a burst of 10 distinct frames
    N       save the current frame as negative_XXXXXX.jpg
    Q / Esc quit

By default images are written outside ``src`` to:
``PROJECT_ROOT/datasets/tray_yolo_v1/raw/images``.
Set ``--output-dir`` or ``G2_TRAY_DATASET_DIR`` to override this location.
Saved files never contain the on-screen overlay. A CSV manifest records camera
and capture metadata for every image.

Runtime baseline
----------------
ROS 2 Humble; /usr/bin/python3.10; agibot_gdk 4.1.5; OpenCV.

PyCharm Run bootstrap
---------------------
When this file is run directly, v2 re-executes itself once with the system
``/usr/bin/python3.10`` and the verified GDK 4.1.5 package/runtime paths. It
disables Python user-site packages and verifies ``agibot_gdk.__file__`` before
opening the camera. This prevents the incompatible legacy ``~/.local`` binding
from being loaded, without changing the existing PyCharm interpreter setting.

Before importing GDK, v2 also detects exactly one local ``10.42.1.*`` IPv4
address and applies the verified AORTA environment: that address as
``LOCATOR_IP``, ``http://10.42.1.101:2379`` as ``AORTA_DISCOVERY_URI``, and
``6`` as ``AORTA_DISPATCHER_THREAD_NUM``. Missing or ambiguous matching local
addresses are fatal; the program never guesses or falls back to another subnet.
"""

from __future__ import annotations

import argparse
import csv
import fcntl
import importlib.util
import json
import logging
import os
import re
import signal
import socket
import struct
import subprocess
import sys
import time
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Dict, Iterable, Optional, Sequence, Tuple

# These paths are the verified GDK 4.1.5 deployment on the G2 workstation.
EXPECTED_PYTHON = Path("/usr/bin/python3.10")
GDK_PYTHON_ROOT = Path("/home/isaac-workstation/.cache/agibot/app/gdk/lib")
EXPECTED_GDK_INIT = GDK_PYTHON_ROOT / "agibot_gdk" / "__init__.py"
GDK_RUNTIME_DIRS: Tuple[Path, ...] = (
    Path("/home/isaac-workstation/.cache/agibot/app/lib"),
    Path("/home/isaac-workstation/.cache/agibot/app/gdk/build_dep/cpp/x86_64/lib"),
)
AORTA_LOCATOR_PREFIX = "10.42.1."
AORTA_DISCOVERY_URI = "http://10.42.1.101:2379"
AORTA_DISPATCHER_THREAD_NUM = "6"
BOOTSTRAP_MARKER = "G2_GDK415_BOOTSTRAPPED"
SKIP_BOOTSTRAP_ENV = "G2_200_SKIP_GDK_BOOTSTRAP"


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
                # Interfaces with no IPv4 address are expected and are ignored.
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

    return {
        "PYTHONNOUSERSITE": "1",
        "PYTHONPATH": str(GDK_PYTHON_ROOT),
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
    """Re-exec once with the verified GDK 4.1.5 interpreter and runtime.

    ``LD_LIBRARY_PATH`` must be correct when the Python process starts; merely
    changing it immediately before importing a native module is not reliable.
    Therefore direct PyCharm Run uses ``os.execve`` once, while retaining the
    same console, script, and script parameters.
    """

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
        "-s",  # disable user-site packages in addition to PYTHONNOUSERSITE=1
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


# Bootstrap before importing OpenCV/NumPy or any GDK native extension. Imports
# (for offline unit tests) do not re-exec; only direct Run does.
if __name__ == "__main__":
    try:
        bootstrap_current_gdk_runtime()
    except GDKBootstrapConfigurationError as exc:
        print(
            f"FATAL [{exc.__class__.__name__}]: {exc}",
            file=sys.stderr,
            flush=True,
        )
        raise SystemExit(2)

import cv2
import numpy as np

LOGGER = logging.getLogger("g2_vision_200")
PROGRAM = "200_g2_tray_dataset_capture_v2"
GDK_TARGET_VERSION = "4.1.5"
SOURCE_NAME = "g2_head_color"
DEFAULT_CAMERA_TIMEOUT_MS = 1000.0
DEFAULT_INIT_WAIT_S = 2.0
DEFAULT_RETRY_DELAY_S = 0.03
DEFAULT_BURST_COUNT = 10
DEFAULT_BURST_INTERVAL_S = 0.20
DEFAULT_JPEG_QUALITY = 95
DEFAULT_WINDOW_NAME = "G2 Vision 200 - Tray Dataset Capture"
DEFAULT_SCREEN_WIDTH = 1920
DEFAULT_SCREEN_HEIGHT = 1080
DEFAULT_FALLBACK_PREVIEW_WIDTH = 1280
DEFAULT_FALLBACK_PREVIEW_HEIGHT = 720
DEFAULT_PREVIEW_FRACTION = 0.72
MIN_PREVIEW_WIDTH = 960
MIN_PREVIEW_HEIGHT = 540

_STOP_REQUESTED = False


def import_current_gdk() -> Tuple[Any, Path]:
    """Import and verify the approved GDK 4.1.5 Python binding.

    Error categories deliberately distinguish a missing package from native
    runtime/linker failures and from accidentally loading the legacy user-site
    binding.
    """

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
            "Check the named .so dependency; do not fall back to the legacy ~/.local binding."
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
    """Return auditable runtime details for console and session reports."""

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
class SavedFrame:
    """One successfully persisted raw dataset image."""

    filename: str
    sample_kind: str
    capture_mode: str
    saved_at_utc: str
    host_timestamp_ns: int
    frame_timestamp_ns: int
    width: int
    height: int
    source: str
    encoding: str
    color_format: str
    bit_depth: int


@dataclass
class SessionStats:
    """Counters shown in the UI and written at shutdown."""

    frames_received: int = 0
    duplicate_frames_skipped: int = 0
    camera_timeouts: int = 0
    decode_errors: int = 0
    images_saved: int = 0
    tray_saved: int = 0
    negative_saved: int = 0
    save_errors: int = 0


def _signal_handler(signum: int, _frame: Any) -> None:
    global _STOP_REQUESTED
    _STOP_REQUESTED = True
    LOGGER.info("Stop requested by signal %s", signum)


def _enum_text(value: Any) -> str:
    """Return a stable text form for a Python enum or string."""

    name = getattr(value, "name", None)
    return str(name if name is not None else value)


def _image_payload(image: Any) -> np.ndarray:
    """Read the byte/array payload exposed by the GDK Python binding."""

    payload = getattr(image, "data", None)
    if payload is None:
        payload = getattr(image, "data_view", None)
    if payload is None:
        raise ValueError("GDK Image exposes neither data nor data_view")
    try:
        array = np.asarray(payload)
    except Exception as exc:
        raise ValueError("GDK image payload cannot be converted to a NumPy array") from exc
    if array.size == 0:
        raise ValueError("GDK image payload is empty")
    return array


def decode_gdk_color(image: Any) -> np.ndarray:
    """Decode a GDK 4.1.5 Image into an OpenCV BGR uint8 frame.

    JPEG/PNG plus uncompressed GRAY8/RGB/BGR/RGBA/BGRA are supported. YUV,
    Bayer, depth, and unsupported bit depths are rejected rather than being
    silently saved with incorrect colors.
    """

    if image is None:
        raise ValueError("GDK returned no image")

    width = int(getattr(image, "width", 0))
    height = int(getattr(image, "height", 0))
    if width <= 0 or height <= 0:
        raise ValueError(f"Invalid GDK image size: {width}x{height}")

    encoding = _enum_text(getattr(image, "encoding", "")).upper()
    color_format = _enum_text(getattr(image, "color_format", "")).upper()
    bit_depth = int(getattr(image, "bit_depth", 8) or 8)
    data = _image_payload(image)

    if "JPEG" in encoding or "JPG" in encoding or "PNG" in encoding:
        decoded = cv2.imdecode(np.asarray(data, dtype=np.uint8).reshape(-1), cv2.IMREAD_COLOR)
        if decoded is None:
            raise ValueError(f"OpenCV failed to decode compressed GDK image ({encoding})")
        return np.ascontiguousarray(decoded)

    unsupported = ("YUV", "NV12", "NV21", "BAYER", "Z16")
    if any(token in color_format for token in unsupported):
        raise ValueError(f"Unsupported Head Color format: {color_format}")
    if bit_depth != 8:
        raise ValueError(f"Unsupported uncompressed Head Color bit depth: {bit_depth}")

    if "RGBA" in color_format or "BGRA" in color_format:
        channels = 4
    elif "GRAY" in color_format:
        channels = 1
    else:
        channels = 3

    if data.ndim == 1:
        expected = width * height * channels
        if data.size != expected:
            # Some bindings provide a compressed payload but unreliable enum
            # metadata. A read-only decode attempt is safe and avoids data loss.
            decoded = cv2.imdecode(
                np.asarray(data, dtype=np.uint8).reshape(-1), cv2.IMREAD_COLOR
            )
            if decoded is None:
                raise ValueError(
                    "GDK payload size does not match metadata and is not decodable: "
                    f"bytes={data.size}, expected={expected}, format={color_format}"
                )
            return np.ascontiguousarray(decoded)
        shape: Tuple[int, ...]
        shape = (height, width) if channels == 1 else (height, width, channels)
        data = data.reshape(shape)

    data = data.astype(np.uint8, copy=False)
    if data.ndim == 2:
        if data.shape != (height, width):
            raise ValueError(
                f"GDK metadata/array mismatch: metadata={width}x{height}, array={data.shape}"
            )
        return np.ascontiguousarray(cv2.cvtColor(data, cv2.COLOR_GRAY2BGR))
    if data.ndim != 3 or data.shape[0] != height or data.shape[1] != width:
        raise ValueError(
            f"Unsupported GDK image array shape {data.shape}; metadata={width}x{height}"
        )

    if "RGBA" in color_format:
        frame = cv2.cvtColor(data, cv2.COLOR_RGBA2BGR)
    elif "BGRA" in color_format:
        frame = cv2.cvtColor(data, cv2.COLOR_BGRA2BGR)
    elif "RGB" in color_format and "BGR" not in color_format:
        frame = cv2.cvtColor(data, cv2.COLOR_RGB2BGR)
    elif "BGR" in color_format or not color_format:
        frame = data
    else:
        raise ValueError(f"Unsupported Head Color format: {color_format}")
    return np.ascontiguousarray(frame)


def find_project_root(start: Path) -> Optional[Path]:
    """Find the nearest ancestor that contains the project's ``src`` folder."""

    for candidate in (start, *start.parents):
        if candidate.name == "dual_arm_grasping_blue_basin":
            return candidate
        if (candidate / "src").is_dir() and (candidate / "src" / "vision").is_dir():
            return candidate
    return None


def resolve_output_dir(cli_value: Optional[Path]) -> Path:
    """Resolve dataset storage without placing captured images under source code."""

    if cli_value is not None:
        return cli_value.expanduser().resolve()
    env_value = os.environ.get("G2_TRAY_DATASET_DIR")
    if env_value:
        return Path(env_value).expanduser().resolve()
    project_root = find_project_root(Path(__file__).resolve().parent)
    if project_root is None:
        project_root = find_project_root(Path.cwd().resolve())
    if project_root is None:
        project_root = Path.cwd().resolve()
        LOGGER.warning(
            "Project root was not detected; dataset root falls back to current directory: %s",
            project_root,
        )
    return project_root / "datasets" / "tray_yolo_v1" / "raw" / "images"


class DatasetWriter:
    """Atomically save raw frames and append a traceable CSV manifest."""

    _NAME_RE = re.compile(r"^(tray|negative)_(\d+)\.(?:jpg|png)$", re.IGNORECASE)
    _MANIFEST_FIELDS: Sequence[str] = tuple(SavedFrame.__dataclass_fields__.keys())

    def __init__(self, output_dir: Path, image_format: str, jpeg_quality: int) -> None:
        self.output_dir = output_dir
        self.image_format = image_format.lower()
        self.jpeg_quality = jpeg_quality
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self._next: Dict[str, int] = {"tray": 1, "negative": 1}
        self._scan_existing()
        self.manifest_path = self.output_dir.parent / "capture_manifest.csv"
        self.manifest_path.parent.mkdir(parents=True, exist_ok=True)
        is_new = not self.manifest_path.exists() or self.manifest_path.stat().st_size == 0
        self._manifest_handle = self.manifest_path.open(
            "a", encoding="utf-8", newline="", buffering=1
        )
        self._manifest = csv.DictWriter(
            self._manifest_handle, fieldnames=list(self._MANIFEST_FIELDS)
        )
        if is_new:
            self._manifest.writeheader()

    def _scan_existing(self) -> None:
        for path in self.output_dir.iterdir():
            if not path.is_file():
                continue
            match = self._NAME_RE.match(path.name)
            if not match:
                continue
            kind, number = match.group(1).lower(), int(match.group(2))
            self._next[kind] = max(self._next[kind], number + 1)

    def save(
        self,
        frame: np.ndarray,
        image: Any,
        sample_kind: str,
        capture_mode: str,
    ) -> SavedFrame:
        if sample_kind not in self._next:
            raise ValueError(f"Unsupported sample kind: {sample_kind}")
        if frame.dtype != np.uint8 or frame.ndim != 3 or frame.shape[2] != 3:
            raise ValueError(f"Expected BGR uint8 frame, got dtype={frame.dtype}, shape={frame.shape}")

        number = self._next[sample_kind]
        extension = ".jpg" if self.image_format == "jpg" else ".png"
        while True:
            filename = f"{sample_kind}_{number:06d}{extension}"
            target = self.output_dir / filename
            if not target.exists():
                break
            number += 1
        temporary = self.output_dir / f".{target.stem}.tmp{target.suffix}"

        params = (
            [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality]
            if self.image_format == "jpg"
            else [cv2.IMWRITE_PNG_COMPRESSION, 3]
        )
        try:
            if not cv2.imwrite(str(temporary), frame, params):
                raise OSError(f"OpenCV failed to write temporary image: {temporary}")
            if temporary.stat().st_size <= 0:
                raise OSError(f"Temporary image is empty: {temporary}")
            os.replace(temporary, target)
        except Exception:
            try:
                temporary.unlink(missing_ok=True)
            except Exception:
                pass
            raise

        self._next[sample_kind] = number + 1
        frame_timestamp_ns = int(getattr(image, "timestamp_ns", 0) or 0)
        record = SavedFrame(
            filename=filename,
            sample_kind=sample_kind,
            capture_mode=capture_mode,
            saved_at_utc=datetime.now(timezone.utc).isoformat(),
            host_timestamp_ns=time.time_ns(),
            frame_timestamp_ns=frame_timestamp_ns,
            width=int(frame.shape[1]),
            height=int(frame.shape[0]),
            source=SOURCE_NAME,
            encoding=_enum_text(getattr(image, "encoding", "")),
            color_format=_enum_text(getattr(image, "color_format", "")),
            bit_depth=int(getattr(image, "bit_depth", 0) or 0),
        )
        self._manifest.writerow(asdict(record))
        self._manifest_handle.flush()
        return record

    def close(self) -> None:
        if not self._manifest_handle.closed:
            self._manifest_handle.close()


def _parse_xrandr_screen_size(output: str) -> Optional[Tuple[int, int]]:
    """Parse the primary monitor size from ``xrandr --current`` output."""

    primary_pattern = re.compile(
        r"^\S+\s+connected\s+primary\s+(\d+)x(\d+)\+[-\d]+\+[-\d]+",
        re.MULTILINE,
    )
    connected_pattern = re.compile(
        r"^\S+\s+connected(?:\s+primary)?\s+(\d+)x(\d+)\+[-\d]+\+[-\d]+",
        re.MULTILINE,
    )
    current_pattern = re.compile(r"\bcurrent\s+(\d+)\s+x\s+(\d+)\b")
    for pattern in (primary_pattern, connected_pattern, current_pattern):
        match = pattern.search(output)
        if match:
            width, height = int(match.group(1)), int(match.group(2))
            if width >= 640 and height >= 480:
                return width, height
    return None


def detect_screen_resolution() -> Tuple[int, int, str]:
    """Detect the current X11 screen, or use a safe 1920x1080 fallback."""

    try:
        result = subprocess.run(
            ["xrandr", "--current"],
            check=False,
            capture_output=True,
            text=True,
            timeout=2.0,
        )
        if result.returncode == 0:
            detected = _parse_xrandr_screen_size(result.stdout)
            if detected is not None:
                return detected[0], detected[1], "xrandr"
        LOGGER.warning(
            "Screen resolution detection was unavailable; using %dx%d fallback. "
            "xrandr returncode=%s stderr=%s",
            DEFAULT_SCREEN_WIDTH,
            DEFAULT_SCREEN_HEIGHT,
            result.returncode,
            result.stderr.strip(),
        )
    except (FileNotFoundError, OSError, subprocess.SubprocessError) as exc:
        LOGGER.warning(
            "Screen resolution detection failed (%s: %s); using %dx%d fallback",
            exc.__class__.__name__,
            exc,
            DEFAULT_SCREEN_WIDTH,
            DEFAULT_SCREEN_HEIGHT,
        )
    return DEFAULT_SCREEN_WIDTH, DEFAULT_SCREEN_HEIGHT, "fallback_1920x1080"


def calculate_preview_size(
    screen_width: int,
    screen_height: int,
    fraction: float = DEFAULT_PREVIEW_FRACTION,
) -> Tuple[int, int]:
    """Choose a large window of about 72% of each screen dimension."""

    if screen_width <= 0 or screen_height <= 0:
        raise ValueError("Screen dimensions must be positive")
    if not 0.5 <= fraction <= 0.95:
        raise ValueError("Preview fraction must be in [0.5, 0.95]")
    maximum_width = max(320, screen_width - 80)
    maximum_height = max(240, screen_height - 100)
    width = min(maximum_width, max(MIN_PREVIEW_WIDTH, int(round(screen_width * fraction))))
    height = min(maximum_height, max(MIN_PREVIEW_HEIGHT, int(round(screen_height * fraction))))
    return max(320, width), max(240, height)


def make_letterboxed_preview(frame: np.ndarray, target_size: Tuple[int, int]) -> np.ndarray:
    """Fit a frame into a black canvas without changing its aspect ratio."""

    target_width, target_height = target_size
    if target_width <= 0 or target_height <= 0:
        raise ValueError(f"Invalid preview target size: {target_size}")
    if frame.ndim != 3 or frame.shape[2] != 3:
        raise ValueError(f"Expected BGR preview frame, got shape={frame.shape}")
    frame_height, frame_width = frame.shape[:2]
    scale = min(target_width / frame_width, target_height / frame_height)
    display_width = max(1, min(target_width, int(round(frame_width * scale))))
    display_height = max(1, min(target_height, int(round(frame_height * scale))))
    interpolation = cv2.INTER_CUBIC if scale > 1.0 else cv2.INTER_AREA
    resized = cv2.resize(frame, (display_width, display_height), interpolation=interpolation)
    canvas = np.zeros((target_height, target_width, 3), dtype=np.uint8)
    left = (target_width - display_width) // 2
    top = (target_height - display_height) // 2
    canvas[top : top + display_height, left : left + display_width] = resized
    return canvas


def initialize_preview_window(
    window_name: str,
    screen_size: Tuple[int, int],
    preview_size: Tuple[int, int],
) -> None:
    """Create a user-resizable, centered OpenCV window with aspect preservation."""

    flags = cv2.WINDOW_NORMAL | getattr(cv2, "WINDOW_KEEPRATIO", 0)
    flags |= getattr(cv2, "WINDOW_GUI_EXPANDED", 0)
    cv2.namedWindow(window_name, flags)
    cv2.resizeWindow(window_name, preview_size[0], preview_size[1])
    x = max(0, (screen_size[0] - preview_size[0]) // 2)
    y = max(0, (screen_size[1] - preview_size[1]) // 2)
    cv2.moveWindow(window_name, x, y)


def _fit_text(text: str, max_width: int, scale: float, thickness: int) -> str:
    """Truncate one UI line by measured pixel width, not character count."""

    if cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, scale, thickness)[0][0] <= max_width:
        return text
    suffix = "..."
    candidate = text
    while candidate:
        candidate = candidate[:-1]
        fitted = candidate.rstrip() + suffix
        if cv2.getTextSize(
            fitted, cv2.FONT_HERSHEY_SIMPLEX, scale, thickness
        )[0][0] <= max_width:
            return fitted
    return suffix


def draw_overlay(
    frame: np.ndarray,
    stats: SessionStats,
    output_dir: Path,
    burst_count: int,
    burst_remaining: int,
    last_status: str,
    preview_size: Tuple[int, int],
) -> np.ndarray:
    """Build a large letterboxed UI; the raw source frame is never modified."""

    canvas = make_letterboxed_preview(frame, preview_size)
    height, width = canvas.shape[:2]
    ui_scale = max(0.78, min(1.35, width / 1280.0))
    title_scale = ui_scale * 1.05
    body_scale = ui_scale * 0.86
    small_scale = ui_scale * 0.70
    line_step = max(34, int(round(39 * ui_scale)))
    panel_height = min(height - 20, max(205, int(round(225 * ui_scale))))
    overlay = canvas.copy()
    cv2.rectangle(overlay, (0, 0), (width, panel_height), (0, 0, 0), -1)
    cv2.addWeighted(overlay, 0.73, canvas, 0.27, 0.0, canvas)

    lines = [
        ("200 v2 G2 Tray Dataset Capture | CAMERA ONLY / NO MOTION", title_scale),
        (
            f"Camera: Head Color | Saved: {stats.images_saved} "
            f"(tray {stats.tray_saved}, negative {stats.negative_saved})",
            body_scale,
        ),
        (
            f"[S] Save tray   [B] Burst {burst_count}   "
            "[N] Save negative   [Q/Esc] Quit",
            body_scale,
        ),
        (f"Burst remaining: {burst_remaining} | {last_status}", body_scale),
        (f"Output: {output_dir}", small_scale),
    ]
    margin = max(16, int(round(20 * ui_scale)))
    y = max(33, int(round(38 * ui_scale)))
    for index, (text, scale) in enumerate(lines):
        thickness = 2 if index == 0 else max(1, int(round(ui_scale)))
        color = (0, 255, 255) if index == 0 else (235, 235, 235)
        fitted = _fit_text(text, width - 2 * margin, scale, thickness)
        # Dark outline keeps text readable over both the image and letterbox.
        cv2.putText(
            canvas,
            fitted,
            (margin, y),
            cv2.FONT_HERSHEY_SIMPLEX,
            scale,
            (0, 0, 0),
            thickness + 3,
            cv2.LINE_AA,
        )
        cv2.putText(
            canvas,
            fitted,
            (margin, y),
            cv2.FONT_HERSHEY_SIMPLEX,
            scale,
            color,
            thickness,
            cv2.LINE_AA,
        )
        y += line_step
    return canvas


def write_session_summary(
    output_dir: Path,
    stats: SessionStats,
    started_at_utc: str,
    ended_at_utc: str,
    args: argparse.Namespace,
    gdk_module_file: Path,
    preview_info: Dict[str, Any],
) -> Path:
    """Write a small, non-destructive run summary next to the manifest."""

    summaries = output_dir.parent / "sessions"
    summaries.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    path = summaries / f"capture_session_{stamp}.json"
    payload = {
        "program": PROGRAM,
        "gdk_target_version": GDK_TARGET_VERSION,
        "safety_boundary": "READ_ONLY_CAMERA_ONLY_NO_MOTION",
        "runtime": runtime_diagnostics(gdk_module_file),
        "started_at_utc": started_at_utc,
        "ended_at_utc": ended_at_utc,
        "output_dir": str(output_dir),
        "settings": {
            "image_format": args.image_format,
            "jpeg_quality": args.jpeg_quality,
            "burst_count": args.burst_count,
            "burst_interval_s": args.burst_interval,
            "auto_interval_s": args.auto_interval,
            "preview": preview_info,
        },
        "stats": asdict(stats),
    }
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    return path


def run_capture(args: argparse.Namespace) -> int:
    """Run read-only G2 Head Color acquisition and manual dataset capture."""

    agibot_gdk, gdk_module_file = import_current_gdk()

    output_dir = resolve_output_dir(args.output_dir)
    writer = DatasetWriter(output_dir, args.image_format, args.jpeg_quality)
    stats = SessionStats()
    started_at_utc = datetime.now(timezone.utc).isoformat()
    initialized = False
    camera = None
    last_timestamp_ns: Optional[int] = None
    last_status = "Ready"
    burst_remaining = 0
    next_burst_at = 0.0
    next_auto_at = time.monotonic() + args.auto_interval if args.auto_interval > 0 else 0.0
    if args.no_display:
        screen_size = (0, 0)
        preview_size = (0, 0)
        screen_source = "display_disabled"
    else:
        screen_width, screen_height, screen_source = detect_screen_resolution()
        screen_size = (screen_width, screen_height)
        if screen_source == "fallback_1920x1080":
            preview_size = (
                DEFAULT_FALLBACK_PREVIEW_WIDTH,
                DEFAULT_FALLBACK_PREVIEW_HEIGHT,
            )
        else:
            preview_size = calculate_preview_size(screen_width, screen_height)
    preview_info: Dict[str, Any] = {
        "enabled": not args.no_display,
        "screen_width": screen_size[0],
        "screen_height": screen_size[1],
        "screen_detection_source": screen_source,
        "window_width": preview_size[0],
        "window_height": preview_size[1],
        "window_fraction": DEFAULT_PREVIEW_FRACTION,
        "aspect_policy": "letterbox_keep_source_ratio",
    }

    print("=" * 64)
    print("200 v2 G2 Tray Dataset Capture")
    print("READ ONLY / CAMERA ONLY / NO MOTION")
    print("=" * 64)
    print(f"Python: {sys.executable}")
    print(f"LOCATOR_IP: {os.environ.get('LOCATOR_IP', '')}")
    print(f"AORTA_DISCOVERY_URI: {os.environ.get('AORTA_DISCOVERY_URI', '')}")
    print(
        "AORTA_DISPATCHER_THREAD_NUM: "
        f"{os.environ.get('AORTA_DISPATCHER_THREAD_NUM', '')}"
    )
    print(f"MODULE_FILE: {gdk_module_file}")
    print("Camera: G2 Head Color")
    if not args.no_display:
        print(
            f"Screen: {screen_size[0]}x{screen_size[1]} ({screen_source}); "
            f"preview window: {preview_size[0]}x{preview_size[1]}; "
            "aspect: preserved/letterboxed"
        )
    print(f"Output: {output_dir}")
    print("[S] Save tray | [B] Burst | [N] Save negative | [Q/Esc] Quit")

    try:
        if not args.no_display:
            initialize_preview_window(args.window_name, screen_size, preview_size)
        result = agibot_gdk.gdk_init()
        if result != agibot_gdk.GDKRes.kSuccess:
            raise RuntimeError(f"GDK initialization failed: {result!r}")
        initialized = True
        camera = agibot_gdk.Camera([agibot_gdk.CameraType.kHeadColor])
        time.sleep(args.init_wait)
        LOGGER.info(
            "GDK target=%s; LOCATOR_IP=%s; AORTA_DISCOVERY_URI=%s; "
            "AORTA_DISPATCHER_THREAD_NUM=%s; MODULE_FILE=%s; source=kHeadColor; "
            "read_only=True; motion_objects_created=False",
            GDK_TARGET_VERSION,
            os.environ.get("LOCATOR_IP", ""),
            os.environ.get("AORTA_DISCOVERY_URI", ""),
            os.environ.get("AORTA_DISPATCHER_THREAD_NUM", ""),
            gdk_module_file,
        )

        while not _STOP_REQUESTED:
            image = camera.get_latest_image(
                agibot_gdk.CameraType.kHeadColor, float(args.camera_timeout_ms)
            )
            if image is None:
                stats.camera_timeouts += 1
                last_status = "No frame; retrying"
                time.sleep(args.retry_delay)
                continue

            timestamp_ns = int(getattr(image, "timestamp_ns", 0) or 0)
            if timestamp_ns <= 0:
                timestamp_ns = time.time_ns()
                LOGGER.warning("GDK image has no valid timestamp_ns; using host time for deduplication")
            if timestamp_ns == last_timestamp_ns:
                stats.duplicate_frames_skipped += 1
                time.sleep(args.retry_delay)
                continue
            last_timestamp_ns = timestamp_ns
            stats.frames_received += 1

            try:
                frame = decode_gdk_color(image)
            except Exception as exc:
                stats.decode_errors += 1
                last_status = f"Decode error: {exc}"
                LOGGER.warning("Head Color decode failed: %s", exc)
                time.sleep(args.retry_delay)
                continue

            now = time.monotonic()
            save_request: Optional[Tuple[str, str]] = None
            if burst_remaining > 0 and now >= next_burst_at:
                save_request = ("tray", "burst")
                burst_remaining -= 1
                next_burst_at = now + args.burst_interval
            elif args.auto_interval > 0 and now >= next_auto_at:
                save_request = ("tray", "auto")
                next_auto_at = now + args.auto_interval

            key = -1
            if not args.no_display:
                canvas = draw_overlay(
                    frame,
                    stats,
                    output_dir,
                    args.burst_count,
                    burst_remaining,
                    last_status,
                    preview_size,
                )
                cv2.imshow(args.window_name, canvas)
                key = cv2.waitKey(1) & 0xFF

            if key in (27, ord("q"), ord("Q")):
                break
            if key in (ord("s"), ord("S")):
                save_request = ("tray", "single")
            elif key in (ord("n"), ord("N")):
                save_request = ("negative", "single_negative")
            elif key in (ord("b"), ord("B")):
                burst_remaining = args.burst_count
                next_burst_at = now
                last_status = f"Burst armed: {args.burst_count} frames"

            if save_request is not None:
                sample_kind, capture_mode = save_request
                try:
                    saved = writer.save(frame, image, sample_kind, capture_mode)
                    stats.images_saved += 1
                    if sample_kind == "tray":
                        stats.tray_saved += 1
                    else:
                        stats.negative_saved += 1
                    last_status = f"Saved {saved.filename}"
                    LOGGER.info("Saved raw frame: %s", output_dir / saved.filename)
                except Exception as exc:
                    stats.save_errors += 1
                    last_status = f"Save failed: {exc}"
                    LOGGER.exception("Image save failed")

            if args.max_saved > 0 and stats.images_saved >= args.max_saved:
                LOGGER.info("Reached --max-saved=%d", args.max_saved)
                break
            if args.max_frames > 0 and stats.frames_received >= args.max_frames:
                LOGGER.info("Reached --max-frames=%d", args.max_frames)
                break

        return 0
    finally:
        writer.close()
        if not args.no_display:
            cv2.destroyAllWindows()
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
        ended_at_utc = datetime.now(timezone.utc).isoformat()
        try:
            summary = write_session_summary(
                output_dir,
                stats,
                started_at_utc,
                ended_at_utc,
                args,
                gdk_module_file,
                preview_info,
            )
            LOGGER.info("Session summary: %s", summary)
        except Exception as exc:
            LOGGER.warning("Unable to write session summary: %s", exc)
        LOGGER.info("Capture finished; stats=%s", asdict(stats))


def run_runtime_check_only() -> int:
    """Verify interpreter, native runtime import, and module source; no camera."""

    _agibot_gdk, module_file = import_current_gdk()
    details = runtime_diagnostics(module_file)
    print("=" * 72)
    print("200 v2 GDK 4.1.5 Runtime Check")
    print("READ ONLY / NO CAMERA / NO MOTION")
    print("=" * 72)
    for key, value in details.items():
        print(f"{key}: {value}")
    print("RESULT: PASS")
    print("The approved GDK 4.1.5 binding was imported from the expected source.")
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Capture G2 Head Color images for the tray YOLO dataset (read-only)."
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        help=(
            "Raw image directory. Default: PROJECT_ROOT/datasets/tray_yolo_v1/raw/images; "
            "alternatively set G2_TRAY_DATASET_DIR."
        ),
    )
    parser.add_argument("--image-format", choices=("jpg", "png"), default="jpg")
    parser.add_argument("--jpeg-quality", type=int, default=DEFAULT_JPEG_QUALITY)
    parser.add_argument("--burst-count", type=int, default=DEFAULT_BURST_COUNT)
    parser.add_argument("--burst-interval", type=float, default=DEFAULT_BURST_INTERVAL_S)
    parser.add_argument(
        "--auto-interval",
        type=float,
        default=0.0,
        help="Optional automatic tray-frame interval in seconds; 0 disables auto capture.",
    )
    parser.add_argument("--max-saved", type=int, default=0, help="0 means unlimited.")
    parser.add_argument("--max-frames", type=int, default=0, help="0 means unlimited.")
    parser.add_argument(
        "--runtime-check-only",
        action="store_true",
        help="Verify Python/GDK binding/runtime source and exit without opening the camera.",
    )
    parser.add_argument("--no-display", action="store_true")
    parser.add_argument("--window-name", default=DEFAULT_WINDOW_NAME)
    parser.add_argument("--camera-timeout-ms", type=float, default=DEFAULT_CAMERA_TIMEOUT_MS)
    parser.add_argument("--init-wait", type=float, default=DEFAULT_INIT_WAIT_S)
    parser.add_argument("--retry-delay", type=float, default=DEFAULT_RETRY_DELAY_S)
    parser.add_argument(
        "--log-level",
        choices=("DEBUG", "INFO", "WARNING", "ERROR"),
        default="INFO",
    )
    return parser


def validate_args(args: argparse.Namespace) -> None:
    if not 1 <= args.jpeg_quality <= 100:
        raise ValueError("--jpeg-quality must be in [1, 100]")
    if args.burst_count <= 0:
        raise ValueError("--burst-count must be positive")
    if args.burst_interval < 0 or args.auto_interval < 0:
        raise ValueError("Capture intervals cannot be negative")
    if args.max_saved < 0 or args.max_frames < 0:
        raise ValueError("--max-saved and --max-frames cannot be negative")
    if args.camera_timeout_ms <= 0 or args.init_wait < 0 or args.retry_delay < 0:
        raise ValueError("Camera timeout must be positive; wait/delay values cannot be negative")
    if args.no_display and args.auto_interval <= 0 and not args.runtime_check_only:
        raise ValueError("--no-display requires --auto-interval > 0")


def main(argv: Optional[Iterable[str]] = None) -> int:
    args = build_parser().parse_args(list(argv) if argv is not None else None)
    logging.basicConfig(
        level=getattr(logging, args.log_level),
        format="%(asctime)s %(levelname)s %(name)s: %(message)s",
        stream=sys.stderr,
    )
    validate_args(args)
    LOGGER.info("Program=%s", PROGRAM)
    LOGGER.info("Safety boundary=READ_ONLY; CAMERA_ONLY; NO MOTION")
    if args.runtime_check_only:
        return run_runtime_check_only()
    return run_capture(args)


if __name__ == "__main__":
    signal.signal(signal.SIGINT, _signal_handler)
    signal.signal(signal.SIGTERM, _signal_handler)
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(130)
    except Exception as exc:
        LOGGER.exception("200 v2 failed [%s]: %s", exc.__class__.__name__, exc)
        raise SystemExit(1)
