#!/usr/bin/python3.10
# -*- coding: utf-8 -*-
"""205 v5 - V4 pink-pair gate plus live HSV inspector and manual tuning (read-only).

Purpose
-------
基于 205 V2 的 YOLO 与绿色轮廓几何，检测粘贴在 440 mm 两条长边中部的两个粉色标记。
只在绿色几何和双标记一致性检查同时通过时输出 left/right_reference_px。
V4 使用绿色轮廓拟合局部长边 A/B；无有效双粉色标记时禁止输出参考点。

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
from dataclasses import asdict, dataclass, replace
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


LOGGER = logging.getLogger("g2_vision_205_v5")
PROGRAM = "205_g2_tray_rim_reference_detection_v5"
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
# OpenCV HSV H in [0,179]. 默认粉色为紫红色区，须用真实现场图像调参。
DEFAULT_PINK_H_MIN = 140
DEFAULT_PINK_H_MAX = 179
DEFAULT_PINK_S_MIN = 40  # 粉色较浅时的保守起点；现场 HSV 样本调整
DEFAULT_PINK_V_MIN = 65
DEFAULT_PINK_MIN_AREA_RATIO = 0.00001  # 占 YOLO bbox 面积的比率
DEFAULT_PINK_MAX_AREA_RATIO = 0.045
DEFAULT_PINK_MIN_SOLIDITY = 0.60
DEFAULT_PINK_SEARCH_DISTANCE_RATIO = 0.36  # 至绿色边缘中点的距离 / bbox短边
DEFAULT_PINK_MAX_SEPARATION_ERROR_RATIO = 0.35
DEFAULT_PINK_ROI_MARGIN_RATIO = 0.12
DEFAULT_PINK_PREVIEW_S_MIN = 12  # 只用于候选诊断；绝不作为有效点资格
DEFAULT_PINK_RIM_CONTOUR_DISTANCE_RATIO = 0.24  # 距实际绿色轮廓 / bbox短边
DEFAULT_PINK_ALONG_EDGE_RATIO = 0.45  # 允许距长边中点的局部切向偏移 / 长边长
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
    # V3 字段追加在末尾，保留 V2 构造函数及输出的原始字段供回归/审计。
    green_geometry_valid: bool = False
    green_left_reference_px: Optional[Tuple[float, float]] = None
    green_right_reference_px: Optional[Tuple[float, float]] = None
    marker_valid: bool = False
    pink_candidate_count: int = 0
    pink_near_rim_count: int = 0
    pink_centers_px: Tuple[Tuple[float, float], ...] = ()
    pink_areas_px2: Tuple[float, ...] = ()
    marker_left_offset_px: Optional[float] = None
    marker_right_offset_px: Optional[float] = None
    marker_pair_separation_error_ratio: Optional[float] = None
    reference_source: str = "none"
    quality_status: str = "REJECTED"
    # V4 新增局部几何和逐候选诊断：保留 V3 原字段，方便 JSON 下游审计。
    local_long_edges_px: Tuple[Tuple[Tuple[float, float], Tuple[float, float]], ...] = ()
    marker_candidate_audit: Tuple[Dict[str, Any], ...] = ()
    marker_pair_audit: Optional[Dict[str, Any]] = None
    pink_roi_px: Optional[Tuple[int, int, int, int]] = None
    pink_preview_coverage_ratio: Optional[float] = None
    pink_strict_coverage_ratio: Optional[float] = None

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
    pink_h_min: int = DEFAULT_PINK_H_MIN
    pink_h_max: int = DEFAULT_PINK_H_MAX
    pink_s_min: int = DEFAULT_PINK_S_MIN
    pink_v_min: int = DEFAULT_PINK_V_MIN
    pink_min_area_ratio: float = DEFAULT_PINK_MIN_AREA_RATIO
    pink_max_area_ratio: float = DEFAULT_PINK_MAX_AREA_RATIO
    pink_min_solidity: float = DEFAULT_PINK_MIN_SOLIDITY
    pink_search_distance_ratio: float = DEFAULT_PINK_SEARCH_DISTANCE_RATIO
    pink_max_separation_error_ratio: float = DEFAULT_PINK_MAX_SEPARATION_ERROR_RATIO
    pink_roi_margin_ratio: float = DEFAULT_PINK_ROI_MARGIN_RATIO
    pink_preview_s_min: int = DEFAULT_PINK_PREVIEW_S_MIN
    pink_rim_contour_distance_ratio: float = DEFAULT_PINK_RIM_CONTOUR_DISTANCE_RATIO
    pink_along_edge_ratio: float = DEFAULT_PINK_ALONG_EDGE_RATIO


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
        self.latest_result: Optional[Dict[str, Any]] = None
        self.green_geometry_valid_frames = 0
        self.marker_candidate_frames = 0
        self.marker_valid_frames = 0
        self.candidate_reject_counts: Dict[str, int] = {}
        self.candidate_edge_counts: Dict[str, int] = {}

    def record(self, result: RimDetection205) -> None:
        self.frames += 1
        self.latest_result = result.to_dict()
        for candidate in result.marker_candidate_audit:
            edge = candidate.get("assigned_edge") or "unassigned"
            self.candidate_edge_counts[edge] = self.candidate_edge_counts.get(edge, 0) + 1
            for reason in candidate.get("reject_reasons", ()):
                self.candidate_reject_counts[reason] = self.candidate_reject_counts.get(reason, 0) + 1
        if result.green_geometry_valid:
            self.green_geometry_valid_frames += 1
        if result.pink_candidate_count > 0:
            self.marker_candidate_frames += 1
        if result.marker_valid:
            self.marker_valid_frames += 1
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
            "mode": "tray_rim_reference_detection_pink_marker_local_long_edges",
            "created_at_utc": utc_now_iso(),
            "session_started_at_utc": self.started_at_utc,
            "session_ended_at_utc": self.ended_at_utc,
            "stop_reason": self.stop_reason,
            "status": "COMPLETE" if self.frames > 0 else "NO_FRAMES",
            "output_contract": {
                "target": "one pink marker on each of the two local 440 mm long tray rim edges",
                "label_note": "left/right are pixel display aliases, not robot left/right arms; use marker_pair_audit for local edge A/B",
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
                "green_geometry_valid_frames": self.green_geometry_valid_frames,
                "marker_candidate_frames": self.marker_candidate_frames,
                "marker_valid_frames": self.marker_valid_frames,
                "geometry_valid_ratio": self.geometry_valid_frames / self.frames if self.frames else 0.0,
                "reject_counts": self.reject_counts,
                "candidate_reject_counts": self.candidate_reject_counts,
                "candidate_edge_counts": self.candidate_edge_counts,
                "reference_separation_px": scalar_statistics(self.reference_separations),
                "pixel_aspect_ratio": scalar_statistics(self.aspect_ratios),
            },
            "latest_valid_result": self.latest_valid,
            "latest_frame_result": self.latest_result,
            "validation_status": "REAL_ROBOT_NOT_VERIFIED",
            "marker_configuration_note": "Lower-S HSV preview is diagnosis only; verified mask needs HSV, area, rim, contour and pair gates. Calibrate on live images.",
            "interpretation_notes": [
                "V4 rejects absent/ambiguous pink pairs, matches each pink marker to one LOCAL 440-mm long edge and cross-checks the green contour; no fallback to green-only points.",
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
        pink_h_min=args.pink_h_min,
        pink_h_max=args.pink_h_max,
        pink_s_min=args.pink_s_min,
        pink_v_min=args.pink_v_min,
        pink_min_area_ratio=args.pink_min_area_ratio,
        pink_max_area_ratio=args.pink_max_area_ratio,
        pink_min_solidity=args.pink_min_solidity,
        pink_search_distance_ratio=args.pink_search_distance_ratio,
        pink_max_separation_error_ratio=args.pink_max_separation_error_ratio,
        pink_roi_margin_ratio=args.pink_roi_margin_ratio,
        pink_preview_s_min=args.pink_preview_s_min,
        pink_rim_contour_distance_ratio=args.pink_rim_contour_distance_ratio,
        pink_along_edge_ratio=args.pink_along_edge_ratio,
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

    # 局部长边定义：按照法向量投影确定 A/B，杜绝把图像水平左右当作几何有效性门。
    # 长轴 tangent 表示盆沿 440 mm 方向，normal 表示两条长边之间 320 mm 方向。
    long_edges = [(box_local[index], box_local[(index + 1) % 4]) for index in long_indices]
    tangent = long_edges[0][1] - long_edges[0][0]
    tangent /= np.linalg.norm(tangent)
    normal = np.array((-tangent[1], tangent[0]))
    if normal[0] < -1e-9 or (abs(normal[0]) <= 1e-9 and normal[1] < 0):
        normal = -normal
    ordered_edges = sorted(long_edges, key=lambda edge: float(np.dot((edge[0]+edge[1])/2, normal)))
    long_midpoints_global = [(start+end)/2 + np.array([rx1, ry1], np.float64)
                             for start, end in ordered_edges]
    left, right = sorted(long_midpoints_global, key=lambda point: (float(point[0]), float(point[1])))
    delta = right - left
    separation = float(np.linalg.norm(delta))
    if separation < 1.0 or not math.isfinite(separation):
        return invalid_rim_result(timestamp_ns, detection, "local_long_edges_degenerate",
                                  mask_coverage_ratio=mask_coverage), None, _full_frame_mask(frame.shape[:2], mask, rx1, ry1)
    horizontal_separation = float(abs(delta[0]))  # 仅审计，不再是门控条件
    short_indices = [index for index in range(4) if index not in long_indices]
    box_global = box_local + np.array([rx1, ry1], dtype=np.float64)
    contour_global = contour + np.array([[[rx1, ry1]]], dtype=contour.dtype)
    long_angle = normalized_line_angle_deg(ordered_edges[0][0], ordered_edges[0][1])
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
        local_long_edges_px=tuple(
            (tuple(map(float, a + [rx1, ry1])), tuple(map(float, b + [rx1, ry1])))
            for a, b in ordered_edges
        ),
    )
    return result, contour_global, _full_frame_mask(frame.shape[:2], mask, rx1, ry1)



def build_pink_mask(roi: np.ndarray, config: RimDetectorConfig) -> np.ndarray:
    """可接受 HSV 蒙版（BGR 输入）；较低饱和度仍需通过色相和面积检查。"""
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (config.pink_h_min, config.pink_s_min, config.pink_v_min),
                       (config.pink_h_max, 255, 255))
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
    return cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=1)


def _candidate_stats(hsv: np.ndarray, contour: np.ndarray) -> Dict[str, float]:
    fill = np.zeros(hsv.shape[:2], np.uint8)
    cv2.drawContours(fill, [contour], -1, 255, -1)
    pixels = hsv[fill != 0]
    return {key: float(np.median(pixels[:, i])) for i, key in enumerate(('h_median', 's_median', 'v_median'))}


def detect_pink_markers(
    frame: np.ndarray,
    detection: Detection201Input,
    timestamp_ns: int,
    config: RimDetectorConfig,
) -> Tuple[RimDetection205, Optional[np.ndarray], Optional[np.ndarray]]:
    """局部 A/B 两条 440mm 长边配对，粉色 HSV、绿轮廓、ROI 及几何逐级审计。

    输出仍采用 V3 的 left/right_reference_px 契约：仅双标记全部门控通过才非空。
    返回的第三项为低饱和候选预览 mask，仅用于 UI，绝不等于有效判定。
    """
    green, contour, green_mask = detect_rim_references(frame, detection, timestamp_ns, config)
    guarded = replace(green, green_geometry_valid=green.geometry_valid,
                      green_left_reference_px=green.left_reference_px,
                      green_right_reference_px=green.right_reference_px,
                      geometry_valid=False, left_reference_px=None, right_reference_px=None,
                      reference_separation_px=None, reference_horizontal_separation_px=None,
                      method="yolo_green_local_long_edges_plus_pink_contour_gate",
                      reference_source="none", quality_status="REJECTED",
                      reject_reason="pink_pair_not_verified")
    if not detection.detected or detection.bbox is None:
        return replace(guarded, reject_reason=green.reject_reason or "tray_not_detected"), contour, None
    x1, y1, x2, y2 = detection.bbox
    bw, bh = x2-x1, y2-y1
    if bw < 40 or bh < 40:
        return replace(guarded, reject_reason="bbox_too_small"), contour, None
    pad = int(round(min(bw, bh) * config.pink_roi_margin_ratio))
    h, w = frame.shape[:2]
    rx1, ry1, rx2, ry2 = max(0, x1-pad), max(0, y1-pad), min(w, x2+pad), min(h, y2+pad)
    guarded = replace(guarded, pink_roi_px=(rx1, ry1, rx2, ry2))
    roi = frame[ry1:ry2, rx1:rx2]
    if roi.size == 0:
        return replace(guarded, reject_reason="pink_roi_empty"), contour, None
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    # 两种 HSV：preview 宽松用于定位低饱和度胶贴，strict 用于真正判定。
    preview = cv2.inRange(hsv, (config.pink_h_min, config.pink_preview_s_min, config.pink_v_min),
                          (config.pink_h_max, 255, 255))
    strict = build_pink_mask(roi, config)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
    preview = cv2.morphologyEx(preview, cv2.MORPH_OPEN, kernel, iterations=1)
    full_mask = _full_frame_mask(frame.shape[:2], preview, rx1, ry1)
    guarded = replace(guarded, pink_preview_coverage_ratio=float(np.count_nonzero(preview)/preview.size),
                      pink_strict_coverage_ratio=float(np.count_nonzero(strict)/strict.size))
    components, _ = cv2.findContours(preview, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    area_base = float(bw*bh)
    audits = []
    for c in components:
        area = float(cv2.contourArea(c))
        if area < 1.0:  # 排除无法计算可信质心的像素噪声
            continue
        m = cv2.moments(c)
        if m['m00'] <= 0:
            continue
        center = (float(m['m10']/m['m00']+rx1), float(m['m01']/m['m00']+ry1))
        ratio = area/area_base
        hull_area = float(cv2.contourArea(cv2.convexHull(c)))
        solidity = area/hull_area if hull_area > 0 else 0.0
        color = _candidate_stats(hsv, c)
        candidate_mask = np.zeros(preview.shape, np.uint8)
        cv2.drawContours(candidate_mask, [c], -1, 255, -1)
        preview_pixels = int(np.count_nonzero(candidate_mask))
        strict_pixels = int(np.count_nonzero(cv2.bitwise_and(strict, candidate_mask)))
        strict_fraction = strict_pixels / max(preview_pixels, 1)
        reasons = []
        if color['s_median'] < config.pink_s_min:
            reasons.append('color_saturation_below_strict_min')
        if strict_fraction < 0.5:
            reasons.append('color_strict_mask_support_insufficient')
        if not config.pink_min_area_ratio <= ratio <= config.pink_max_area_ratio:
            reasons.append('area_out_of_range')
        if solidity < config.pink_min_solidity:
            reasons.append('solidity_below_min')
        if not x1-pad <= center[0] < x2+pad or not y1-pad <= center[1] < y2+pad:
            reasons.append('roi_outside')
        audits.append({'center_px': center, 'area_px2': area, 'area_ratio': ratio,
                       'solidity': solidity, 'hsv': color, 'strict_mask_support_ratio': strict_fraction,
                       'roi_px': [rx1,ry1,rx2,ry2],
                       'local_edge_distances': [], 'green_contour_distance_px': None,
                       'assigned_edge': None, 'reject_reasons': reasons})
    audits.sort(key=lambda o: (o['center_px'][0], o['center_px'][1]))
    guarded = replace(guarded, pink_candidate_count=len(audits),
                      pink_centers_px=tuple(tuple(a['center_px']) for a in audits),
                      pink_areas_px2=tuple(a['area_px2'] for a in audits))
    if not green.geometry_valid or contour is None or len(green.local_long_edges_px) != 2:
        return replace(guarded, marker_candidate_audit=tuple(audits),
                       reject_reason='green_geometry_'+(green.reject_reason or 'invalid')), contour, full_mask
    # 垂距 + 沿长边偏移是料盆局部坐标，而不是图像 x/y 分离。
    edges = [(np.array(a, float), np.array(b, float)) for a,b in green.local_long_edges_px]
    edge_midpoints = [(a+b)/2 for a,b in edges]
    rim_distance_max = config.pink_rim_contour_distance_ratio*min(bw,bh)
    for audit in audits:
        p = np.array(audit['center_px'])
        per_edge = []
        for a,b in edges:
            tangent = (b-a)/np.linalg.norm(b-a)
            along = float(np.dot(p-(a+b)/2, tangent))
            perp = float(abs(np.cross(tangent, p-a)))
            per_edge.append({'perpendicular_px': perp, 'along_midpoint_px': along,
                             'edge_length_px': float(np.linalg.norm(b-a))})
        audit['local_edge_distances'] = per_edge
        signed_distance = float(cv2.pointPolygonTest(contour, tuple(map(float,p)), True))
        audit['green_contour_distance_px'] = abs(signed_distance)
        if abs(signed_distance) > rim_distance_max:
            audit['reject_reasons'].append('green_contour_too_far')
        eligible = []
        for i, q in enumerate(per_edge):
            if (q['perpendicular_px'] <= config.pink_search_distance_ratio*min(bw,bh)
                and abs(q['along_midpoint_px']) <= config.pink_along_edge_ratio*q['edge_length_px']):
                eligible.append(i)
        if len(eligible) != 1:
            audit['reject_reasons'].append('not_on_unique_local_long_edge' if not eligible else 'edge_assignment_ambiguous')
        else:
            audit['assigned_edge'] = 'AB'[eligible[0]]
    guarded = replace(guarded, marker_candidate_audit=tuple(audits))
    by_edge = {key: [] for key in 'AB'}
    for candidate in audits:
        if candidate['assigned_edge'] is not None and not candidate['reject_reasons']:
            by_edge[candidate['assigned_edge']].append(candidate)
    near_count = sum(len(candidates) for candidates in by_edge.values())
    guarded = replace(guarded, pink_near_rim_count=near_count)
    # 即便存在不合格的候选，输出仍必须要求 A/B 各唯一。
    if any(len(value)>1 for value in by_edge.values()):
        return replace(guarded, reject_reason='pink_markers_ambiguous_local_edge'), contour, full_mask
    if not by_edge['A'] or not by_edge['B']:
        if not audits:
            reason = 'pink_marker_missing'
        elif any('color_saturation_below_strict_min' in a['reject_reasons'] for a in audits):
            reason = 'pink_color_rejected'
        elif any('area_out_of_range' in a['reject_reasons'] for a in audits):
            reason = 'pink_area_rejected'
        elif any('green_contour_too_far' in a['reject_reasons'] for a in audits):
            reason = 'pink_green_contour_mismatch'
        else:
            reason = 'pink_markers_not_on_opposite_local_rims'
        return replace(guarded, reject_reason=reason), contour, full_mask
    a, b = by_edge['A'][0], by_edge['B'][0]
    p_a, p_b = np.array(a['center_px']), np.array(b['center_px'])
    vector = p_b-p_a
    green_vector = edge_midpoints[1]-edge_midpoints[0]
    normal = green_vector/np.linalg.norm(green_vector)
    tangential = np.array((-normal[1], normal[0]))
    transverse = float(np.dot(vector, normal))
    along_pair = float(abs(np.dot(vector, tangential)))
    baseline = float(np.linalg.norm(green_vector))
    error_ratio = abs(transverse-baseline)/baseline
    pair_audit = {'edge_a_px': a['center_px'], 'edge_b_px': b['center_px'],
                  'green_short_axis_baseline_px': baseline, 'transverse_separation_px': transverse,
                  'tangential_offset_px': along_pair, 'transverse_error_ratio': error_ratio,
                  'euclidean_separation_px': float(np.linalg.norm(vector)),
                  'green_contour_distance_a_px': a['green_contour_distance_px'],
                  'green_contour_distance_b_px': b['green_contour_distance_px']}
    guarded = replace(guarded, marker_pair_audit=pair_audit,
                      marker_pair_separation_error_ratio=error_ratio,
                      marker_left_offset_px=float((a if p_a[0] <= p_b[0] else b)['local_edge_distances'][0 if p_a[0] <= p_b[0] else 1]['perpendicular_px']),
                      marker_right_offset_px=float((b if p_a[0] <= p_b[0] else a)['local_edge_distances'][1 if p_a[0] <= p_b[0] else 0]['perpendicular_px']))
    if transverse <= 0 or error_ratio > config.pink_max_separation_error_ratio:
        return replace(guarded, reject_reason='pink_pair_transverse_spacing_inconsistent'), contour, full_mask
    if along_pair > config.pink_along_edge_ratio*min(a['local_edge_distances'][0]['edge_length_px'],
                                                    b['local_edge_distances'][1]['edge_length_px']):
        return replace(guarded, reject_reason='pink_pair_longitudinal_misalignment'), contour, full_mask
    # 兼容旧 JSON 键名，但 left/right 只按像素排序，绝非物理左右臂对应关系。
    left,right = sorted((tuple(p_a), tuple(p_b)), key=lambda p: (p[0],p[1]))
    return replace(guarded, geometry_valid=True, marker_valid=True,
                   left_reference_px=left, right_reference_px=right,
                   reference_separation_px=float(np.linalg.norm(vector)),
                   reference_horizontal_separation_px=abs(float(right[0]-left[0])),
                   reference_source='pink_marker_centroids', quality_status='RGB_MARKER_PAIR_VALID',
                   reject_reason=None), contour, full_mask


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
    cv2.putText(canvas, "G2 VISION 205 v5 | HSV LIVE TUNING + V4 GATES", (22, 44),
                cv2.FONT_HERSHEY_SIMPLEX, 0.82, (242, 245, 248), 2, cv2.LINE_AA)
    cv2.putText(canvas, "TWO PINK REFERENCES" if result.geometry_valid else "MARKER PAIR REJECTED",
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
    # 显示盆沿局部 A/B，绿轮廓与所有粉色诊断候选；无效点仅显示，不输出。
    for name, edge in zip('AB', result.local_long_edges_px):
        pa,pb = [tuple(int(round(v)) for v in xy) for xy in edge]
        cv2.line(annotated, pa, pb, (255, 195, 50), 2, cv2.LINE_AA)
        mid = ((pa[0]+pb[0])//2, (pa[1]+pb[1])//2)
        cv2.putText(annotated, 'RIM '+name, mid, cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 195, 50), 2)
    for item in result.marker_candidate_audit:
        center=tuple(int(round(v)) for v in item['center_px'])
        color = (255,0,255) if not item['reject_reasons'] else (80,100,255)
        cv2.circle(annotated, center, 9, color, 2)
        cv2.putText(annotated, item['assigned_edge'] or 'X', (center[0]+9,center[1]+9),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1)
    # 显示绿色算法的推测点，但没有双粉色验证时绝不输出为有效抓取参考点。
    for point in (result.green_left_reference_px, result.green_right_reference_px):
        if point is not None:
            cv2.circle(annotated, tuple(int(round(v)) for v in point), 5, (50, 230, 50), 1, cv2.LINE_AA)
    for p in result.pink_centers_px:
        cp = tuple(int(round(v)) for v in p)
        cv2.circle(annotated, cp, 6, (255, 0, 255), 2, cv2.LINE_AA)
    for label, point, color in (
        ("LEFT PINK", result.left_reference_px, (255, 80, 255)),
        ("RIGHT PINK", result.right_reference_px, (255, 80, 255)),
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
    first_pink = result.marker_candidate_audit[0] if result.marker_candidate_audit else None
    candidate_description = ("--" if first_pink is None else
                             "area=%.6f solidity=%.2f edge=%s" %
                             (first_pink['area_ratio'], first_pink['solidity'], first_pink['assigned_edge']))
    candidate_hsv = ("--" if first_pink is None else
                     "H=%.0f S=%.0f V=%.0f" %
                     (first_pink['hsv']['h_median'], first_pink['hsv']['s_median'], first_pink['hsv']['v_median']))
    lines = [
        f"YOLO detected : {result.detected}",
        f"Pink candidate: {candidate_description}",
        f"Pink HSV med  : {candidate_hsv}",
        f"Pair valid    : {result.geometry_valid}",
        f"Green geom OK : {result.green_geometry_valid}",
        f"Pink preview  : {result.pink_candidate_count} / eligible={result.pink_near_rim_count}",
        f"HSV mask pct  : {result.pink_preview_coverage_ratio} / strict={result.pink_strict_coverage_ratio}",
        f"ROI           : {result.pink_roi_px}",
        f"Confidence    : {result.confidence if result.confidence is not None else '--'}",
        f"Left ref px   : {left_text}",
        f"Right ref px  : {right_text}",
        f"Separation px : {result.reference_separation_px if result.reference_separation_px is not None else '--'}",
        f"Aspect ratio  : {result.pixel_aspect_ratio if result.pixel_aspect_ratio is not None else '--'}",
        f"Long axis deg : {result.long_axis_angle_deg if result.long_axis_angle_deg is not None else '--'}",
        f"Mask coverage : {result.mask_coverage_ratio if result.mask_coverage_ratio is not None else '--'}",
        f"L/R offset px : {result.marker_left_offset_px} / {result.marker_right_offset_px}",
        f"Reject reason : {result.reject_reason or '--'}",
        f"Pair audit    : {result.marker_pair_separation_error_ratio}",
        "Output        : PINK centroid RGB pixels ONLY",
        "Depth / TF    : NOT USED in stage 205",
        "Q/ESC: exit | S: capture | P: save tuning",
    ]
    y = panel_y + 22
    for index, line in enumerate(lines):
        color = (255, 200, 70) if index in (1, 2, 3, 5, 6, 12) else (220, 228, 236)
        cv2.putText(canvas, line, (left_w + 18, y), cv2.FONT_HERSHEY_SIMPLEX,
                    0.45, color, 1, cv2.LINE_AA)
        y += 22

    cv2.rectangle(canvas, (0, height - footer), (width, height), (12, 15, 18), -1)
    cv2.putText(canvas, "205 READ-ONLY HEAD COLOR | NO DEPTH | NO TF | NO ROBOT / ARM / O10 / BASE / HEAD MOTION",
                (24, height - footer + 37), cv2.FONT_HERSHEY_SIMPLEX, 0.58,
                (0, 230, 255), 2, cv2.LINE_AA)
    return canvas


# ------------------------- 205 V5: 只读现场 HSV 测量与调参 -------------------------
# Inspector 原始图像 1:1 展示，鼠标坐标就是 HeadColor 图像像素，不取 Dashboard 缩放坐标。
# 所有交互仅改变 HSV/筛选阈值，不修改 V4 的绿几何、双标记配对和 Fail-Closed 语义。
TUNING_KEYS = {
    "Pink H low": ("pink_h_min", 179, 1),
    "Pink H high": ("pink_h_max", 179, 1),
    "Pink S low": ("pink_s_min", 255, 1),
    "Pink V low": ("pink_v_min", 255, 1),
    "Preview S low": ("pink_preview_s_min", 255, 1),
    "Pink min area x1e6": ("pink_min_area_ratio", 1000, 1000000),
    "Green H low": ("green_h_min", 179, 1),
    "Green H high": ("green_h_max", 179, 1),
    "Green S low": ("saturation_min", 255, 1),
    "Green V low": ("value_min", 255, 1),
    "Green area x1e4": ("min_contour_area_ratio", 5000, 10000),
    "Green aspect x100": ("min_aspect_ratio", 250, 100),
}


class HSVInspector:
    """纯 OpenCV GUI：手动选 ROI → 原始 HSV 分位数；滑块仅更新视觉配置。"""

    def __init__(self, config: RimDetectorConfig, logs_dir: Path) -> None:
        self.config = config
        self.initial_config = asdict(config)
        self.logs_dir = logs_dir
        self.image_window = "205 HSV Inspector - CLICK / DRAG ON RAW RGB"
        self.pink_window = "205 PINK HSV + AREA"
        self.green_window = "205 GREEN HSV + GEOMETRY"
        self.mask_window = "205 HSV MASKS - GREEN / PINK PREVIEW / PINK STRICT"
        self.frame: Optional[np.ndarray] = None
        self.last_result: Optional[RimDetection205] = None
        self.drag_origin: Optional[Tuple[int, int]] = None
        self.drag_current: Optional[Tuple[int, int]] = None
        self.selection: Optional[Tuple[int, int, int, int]] = None
        self.pending_sample = False
        self.samples: List[Dict[str, Any]] = []
        self.changes: List[Dict[str, Any]] = []
        self.saved_files: List[str] = []
        self.validation_error = ""
        self.preview_image: Optional[np.ndarray] = None
        self._last_logged_values: Optional[Tuple[int, ...]] = None

    @staticmethod
    def _noop(_value: int) -> None:
        pass

    def open(self) -> None:
        cv2.namedWindow(self.image_window, cv2.WINDOW_AUTOSIZE)
        cv2.namedWindow(self.mask_window, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(self.mask_window, 960, 300)
        cv2.setMouseCallback(self.image_window, self.on_mouse)
        for name in (self.pink_window, self.green_window):
            cv2.namedWindow(name, cv2.WINDOW_NORMAL)
            cv2.resizeWindow(name, 470, 320)
        for index, (label, (field, upper, scale)) in enumerate(TUNING_KEYS.items()):
            window = self.pink_window if index < 6 else self.green_window
            current = int(round(getattr(self.config, field) * scale))
            cv2.createTrackbar(label, window, current, upper, self._noop)
        self._last_logged_values = self._values()

    def _values(self) -> Tuple[int, ...]:
        return tuple(cv2.getTrackbarPos(label, self.pink_window if i < 6 else self.green_window)
                     for i, label in enumerate(TUNING_KEYS))

    def update_from_sliders(self) -> RimDetectorConfig:
        values = self._values()
        if values == self._last_logged_values:
            return self.config
        fields = {field: value / scale if scale != 1 else value
                  for value, (_label, (field, _upper, scale)) in zip(values, TUNING_KEYS.items())}
        candidate = replace(self.config, **fields)
        error = ""
        if candidate.pink_h_min >= candidate.pink_h_max:
            error = "Pink H min must be < Pink H max"
        elif candidate.green_h_min >= candidate.green_h_max:
            error = "Green H min must be < Green H max"
        elif candidate.pink_preview_s_min > candidate.pink_s_min:
            error = "Preview S must be <= Pink S"
        elif not 0 < candidate.pink_min_area_ratio < candidate.pink_max_area_ratio:
            error = "Pink min area outside (0, Pink max area)"
        elif not 0 < candidate.min_contour_area_ratio < candidate.max_contour_area_ratio:
            error = "Green min area outside (0, Green max area)"
        elif not 1 <= candidate.min_aspect_ratio < candidate.max_aspect_ratio:
            error = "Green min aspect outside [1, Green max aspect)"
        self.validation_error = error
        self._last_logged_values = values
        if error:
            LOGGER.warning("HSV slider values rejected (previous valid settings retained): %s", error)
        elif candidate != self.config:
            self.config = candidate
            self.changes.append({"timestamp_utc": utc_now_iso(), "configuration": asdict(candidate)})
            LOGGER.info("HSV sliders updated pink H=%d..%d S>=%d V>=%d area>=%.6f; green H=%d..%d S>=%d V>=%d",
                        candidate.pink_h_min, candidate.pink_h_max, candidate.pink_s_min,
                        candidate.pink_v_min, candidate.pink_min_area_ratio,
                        candidate.green_h_min, candidate.green_h_max, candidate.saturation_min,
                        candidate.value_min)
        return self.config

    def _clamp_point(self, x: int, y: int) -> Optional[Tuple[int, int]]:
        if self.frame is None:
            return None
        h, w = self.frame.shape[:2]
        if y >= h or x < 0 or y < 0:  # 图像下方是文字区，不能误认为像素。
            return None
        return max(0, min(x, w-1)), max(0, min(y, h-1))

    def on_mouse(self, event: int, x: int, y: int, _flags: int, _userdata: Any) -> None:
        if event == cv2.EVENT_LBUTTONDOWN:
            point = self._clamp_point(x, y)
            if point is not None:
                self.drag_origin = point
                self.drag_current = point
        elif event == cv2.EVENT_MOUSEMOVE and self.drag_origin is not None:
            point = self._clamp_point(x, y)
            if point is not None:
                self.drag_current = point
        elif event == cv2.EVENT_LBUTTONUP and self.drag_origin is not None:
            point = self._clamp_point(x, y) or self.drag_current or self.drag_origin
            a, b = self.drag_origin, point
            x1, x2 = sorted((a[0], b[0]))
            y1, y2 = sorted((a[1], b[1]))
            h, w = self.frame.shape[:2] if self.frame is not None else (0, 0)
            if x2-x1 <= 1 and y2-y1 <= 1:
                # 单击：原像素附近5x5区域，避免单点颜色噪声，同时记录中心像素实测值。
                x1, x2 = max(0, x1-2), min(w-1, x1+2)
                y1, y2 = max(0, y1-2), min(h-1, y1+2)
            self.selection = (x1, y1, min(w, x2+1), min(h, y2+1))
            self.pending_sample = True
            self.drag_origin = None
            self.drag_current = None

    def measure(self, frame: np.ndarray, result: RimDetection205) -> Optional[Dict[str, Any]]:
        if not self.selection:
            return None
        x1, y1, x2, y2 = self.selection
        roi = frame[y1:y2, x1:x2]
        if roi.size == 0:
            return None
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        flat = hsv.reshape(-1, 3)
        stats: Dict[str, Any] = {}
        for i, key in enumerate("HSV"):
            vals = flat[:, i]
            stats[key] = {"min": int(vals.min()), "p05": float(np.percentile(vals, 5)),
                          "median": float(np.median(vals)), "p95": float(np.percentile(vals, 95)),
                          "max": int(vals.max())}
        cx, cy = (x1+x2-1)//2, (y1+y2-1)//2
        pixel_hsv = cv2.cvtColor(frame[cy:cy+1, cx:cx+1], cv2.COLOR_BGR2HSV)[0, 0]
        strict = build_pink_mask(roi, self.config)
        preview = cv2.inRange(hsv, (self.config.pink_h_min, self.config.pink_preview_s_min, self.config.pink_v_min),
                              (self.config.pink_h_max, 255, 255))
        # 与 V4 preview 同样用 3x3 Open，显示通过颜色门控的像素数；不是贴纸真实物理面积。
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
        preview = cv2.morphologyEx(preview, cv2.MORPH_OPEN, kernel, iterations=1)
        n_strict = int(np.count_nonzero(strict))
        n_preview = int(np.count_nonzero(preview))
        bbox_area = ((result.bbox_rgb[2]-result.bbox_rgb[0]) * (result.bbox_rgb[3]-result.bbox_rgb[1])
                     if result.bbox_rgb else None)
        data = {
            "timestamp_utc": utc_now_iso(), "rect_xyxy": [x1, y1, x2, y2], "center_xy": [cx, cy],
            "pixel_bgr": frame[cy, cx].tolist(), "pixel_hsv": pixel_hsv.tolist(),
            "pixels": int(flat.shape[0]), "hsv": stats, "strict_mask_pixels": n_strict,
            "preview_mask_pixels": n_preview, "strict_coverage": n_strict / len(flat),
            "preview_coverage": n_preview / len(flat),
            "strict_pixels_per_yolo_bbox": n_strict / bbox_area if bbox_area else None,
            "yolo_bbox_area_px2": bbox_area,
        }
        return data

    def show(self, frame: np.ndarray, result: RimDetection205) -> None:
        self.frame = frame
        self.last_result = result
        measured = self.measure(frame, result)
        if self.pending_sample:
            self.pending_sample = False
            if measured is not None:
                self.samples.append({**measured, "configuration": asdict(self.config),
                                     "candidate_audit": list(result.marker_candidate_audit)})
                LOGGER.info("HSV SAMPLE #%d %s", len(self.samples), json.dumps(measured, ensure_ascii=False))
        h, w = frame.shape[:2]
        preview = np.full((h + 190, w, 3), (26, 30, 36), dtype=np.uint8)
        preview[:h] = frame
        if self.selection:
            x1, y1, x2, y2 = self.selection
            cv2.rectangle(preview, (x1, y1), (x2-1, y2-1), (0, 255, 255), 1)
        if self.drag_origin is not None and self.drag_current is not None:
            cv2.rectangle(preview, self.drag_origin, self.drag_current, (0, 255, 255), 1)
        text = ["CLICK=5x5 HSV | DRAG=ROI | S=snapshot P=save settings C=clear Q/ESC=exit"]
        if measured is not None:
            stat = measured['hsv']
            text += [f"Center {measured['center_xy']} HSV={measured['pixel_hsv']} BGR={measured['pixel_bgr']}  N={measured['pixels']}",
                     "ROI H p05/50/95=%.1f/%.1f/%.1f S=%.1f/%.1f/%.1f V=%.1f/%.1f/%.1f" %
                     (stat['H']['p05'], stat['H']['median'], stat['H']['p95'],
                      stat['S']['p05'], stat['S']['median'], stat['S']['p95'],
                      stat['V']['p05'], stat['V']['median'], stat['V']['p95']),
                     "Pink strict=%dpx (%.2f%% ROI) preview=%dpx  strict/bbox=%s" %
                     (measured['strict_mask_pixels'], 100*measured['strict_coverage'],
                      measured['preview_mask_pixels'],
                      ('%.6f' % measured['strict_pixels_per_yolo_bbox'] if measured['strict_pixels_per_yolo_bbox'] is not None else '--'))]
        else:
            text += ["Select the REAL pink sticker on EACH rim to measure HSV / mask area", "No ROI selected yet", "--"]
        c = self.config
        text += [f"ACTIVE pink H={c.pink_h_min}..{c.pink_h_max} S>={c.pink_s_min} V>={c.pink_v_min} previewS={c.pink_preview_s_min} minArea={c.pink_min_area_ratio:.6f}",
                 f"ACTIVE green H={c.green_h_min}..{c.green_h_max} S>={c.saturation_min} V>={c.value_min} minArea={c.min_contour_area_ratio:.4f}",
                 ("INVALID SLIDERS: " + self.validation_error if self.validation_error else
                  f"Gate: green={result.green_geometry_valid} pair={result.geometry_valid} reason={result.reject_reason or '--'}")]
        for i, line in enumerate(text):
            cv2.putText(preview, line, (7, h+19+i*25), cv2.FONT_HERSHEY_SIMPLEX,
                        0.41 if w < 900 else 0.52, (65, 105, 255) if self.validation_error and i == 6 else (235, 240, 248), 1, cv2.LINE_AA)
        self.preview_image = preview
        cv2.imshow(self.image_window, preview)
        # 同时展示绿色、粉色候选和严格阈值 mask：白色表示通过该颜色筛选，不代表双点有效。
        cfg = self.config
        green = build_green_mask(frame, cfg)
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        pink_preview = cv2.inRange(hsv, (cfg.pink_h_min, cfg.pink_preview_s_min, cfg.pink_v_min),
                                   (cfg.pink_h_max, 255, 255))
        pink_strict = build_pink_mask(frame, cfg)
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
        pink_preview = cv2.morphologyEx(pink_preview, cv2.MORPH_OPEN, kernel, iterations=1)
        # 可视化为小窗口拼接，不使用 mask 像素作为机器人输出。
        mask_canvas = np.zeros((310, 960, 3), dtype=np.uint8)
        for idx, (label, mask_image) in enumerate((("GREEN MASK", green),
                                                   ("PINK PREVIEW", pink_preview),
                                                   ("PINK STRICT", pink_strict))):
            tile = fit_view(mask_image, 320, 275)
            mask_canvas[35:, idx*320:(idx+1)*320] = tile
            cv2.putText(mask_canvas, label, (idx*320+10, 24), cv2.FONT_HERSHEY_SIMPLEX,
                        0.6, (255, 255, 255), 1, cv2.LINE_AA)
        cv2.imshow(self.mask_window, mask_canvas)

    def save(self, with_png: bool = False) -> Path:
        self.logs_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.utcnow().strftime('%Y%m%d_%H%M%S_%f')
        path = self.logs_dir / f"205_v5_hsv_settings_{stamp}.json"
        data = {"program": PROGRAM, "status": "MANUAL_TUNING_ONLY_NOT_VERIFIED",
                "saved_at_utc": utc_now_iso(), "active_configuration": asdict(self.config),
                "initial_configuration": self.initial_config, "selection_samples": self.samples,
                "tuning_changes": self.changes, "latest_measurement":
                self.measure(self.frame, self.last_result) if self.frame is not None and self.last_result else None,
                "note": "ROI is manually selected; pixel HSV is measured, but color-mask pixels and bounding-box area are NOT physical sticker area."}
        write_report(data, path)
        self.saved_files.append(str(path))
        if with_png and self.preview_image is not None:
            png = path.with_suffix('.png')
            if not cv2.imwrite(str(png), self.preview_image):
                raise OSError(f"Cannot save HSV inspector image: {png}")
            self.saved_files.append(str(png))
        LOGGER.info("HSV tuning %s: %s", "image+settings" if with_png else "settings", path)
        return path

    def window_closed(self) -> bool:
        # OpenCV closed window reports negative visibility, but some headless WMs lack this query.
        try:
            return cv2.getWindowProperty(self.image_window, cv2.WND_PROP_VISIBLE) < 1
        except cv2.error:
            return True


def resolve_model_path(value: Optional[str]) -> Path:
    path = Path(value).expanduser().resolve() if value else (Path(__file__).resolve().parent / DEFAULT_MODEL_RELATIVE).resolve()
    if not path.is_file():
        raise RuntimeError(f"Published tray model does not exist: {path}")
    return path


def default_report_path() -> Path:
    stamp = datetime.utcnow().strftime("%Y%m%d_%H%M%S_%f")
    # 与该料盆项目的其他日志归档位置保持一致；不写入205源码子目录。
    project_root = Path(__file__).resolve().parents[3]  # 205_dir -> vision -> src -> dual_arm_grasping_blue_basin
    return project_root / "reports" / "runtime_logs" / f"205_v5_hsv_tuning_{stamp}.json"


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
    inspector: Optional[HSVInspector] = None
    # V5 的调参日志位于当前项目 reports/runtime_logs（不影响正常报告位置）。
    tuning_dir = args.report.expanduser().resolve().parent if args.report else default_report_path().parent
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
        LOGGER.info("Program=%s; stage=205; RGB-only pink-marker-gated reference detection", PROGRAM)
        LOGGER.info("Manual prerequisite: head pitch %.2f deg; this program never moves the head", DEFAULT_HEAD_PITCH_DEG)
        LOGGER.info("Safety=READ_ONLY_HEAD_COLOR; NO DEPTH; NO TF; NO ROBOT/ARM/O10/BASE/HEAD MOTION")
        if args.display:
            flags = cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO | getattr(cv2, "WINDOW_GUI_NORMAL", 0)
            cv2.namedWindow(args.window_name, flags)
            cv2.resizeWindow(args.window_name, args.window_width, args.window_height)
            cv2.moveWindow(args.window_name, 20, 20)
            inspector = HSVInspector(config, tuning_dir)
            inspector.open()
            LOGGER.info("HSV GUI ready: drag mouse over raw-image Inspector, sliders in PINK/GREEN windows")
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
            if inspector is not None:
                config = inspector.update_from_sliders()
            result, contour, mask = detect_pink_markers(frame, detection, timestamp_ns, config)
            summary.record(result)
            if jsonl_handle is not None:
                jsonl_handle.write(result.to_json() + "\n")
            now = time.monotonic()
            if now - last_status_log >= 1.0:
                LOGGER.info(
                    "marker_pair_valid=%s green_valid=%s pink=%d near=%d left=%s right=%s separation_px=%s reject=%s",
                    result.geometry_valid,
                    result.green_geometry_valid,
                    result.pink_candidate_count,
                    result.pink_near_rim_count,
                    result.left_reference_px,
                    result.right_reference_px,
                    result.reference_separation_px,
                    result.reject_reason,
                )
                last_status_log = now
            if args.display:
                dashboard = render_dashboard(frame, mask, contour, result, args.window_width, args.window_height)
                cv2.imshow(args.window_name, dashboard)
                if inspector is not None:
                    inspector.show(frame, result)
                key = cv2.waitKey(1) & 0xFF
                if inspector is not None and key in (ord('s'), ord('S'), ord('p'), ord('P')):
                    inspector.save(with_png=key in (ord('s'), ord('S')))
                if inspector is not None and key in (ord('c'), ord('C')):
                    inspector.selection = None
                if inspector is not None and inspector.window_closed():
                    stop_reason = "hsv_inspector_window_closed"
                    break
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
            report = summary.report(args, model_path, module_file)
            # 报告中必须记录实际运行的最终阈值，而非 argparse 的启动默认值。
            report['configuration']['detector'] = asdict(config)
            report['hsv_tuning'] = {
                'gui_enabled': inspector is not None,
                'initial_config': inspector.initial_config if inspector else asdict(config),
                'final_config': asdict(config),
                'changes': inspector.changes if inspector else [],
                'manual_roi_samples': inspector.samples if inspector else [],
                'saved_files': inspector.saved_files if inspector else [],
                'measurement_note': 'ROI pixel HSV measured from HeadColor; mask area is not sticker area.'
            }
            report['validation_status'] = 'REAL_ROBOT_NOT_VERIFIED'
            report_path = write_report(report, args.report)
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
        description="205 v5: V4 detection plus read-only live HSV inspector and tunable masks."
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
    parser.add_argument("--pink-h-min", type=int, default=DEFAULT_PINK_H_MIN)
    parser.add_argument("--pink-h-max", type=int, default=DEFAULT_PINK_H_MAX)
    parser.add_argument("--pink-s-min", type=int, default=DEFAULT_PINK_S_MIN)
    parser.add_argument("--pink-v-min", type=int, default=DEFAULT_PINK_V_MIN)
    parser.add_argument("--pink-min-area-ratio", type=float, default=DEFAULT_PINK_MIN_AREA_RATIO)
    parser.add_argument("--pink-max-area-ratio", type=float, default=DEFAULT_PINK_MAX_AREA_RATIO)
    parser.add_argument("--pink-min-solidity", type=float, default=DEFAULT_PINK_MIN_SOLIDITY)
    parser.add_argument("--pink-search-distance-ratio", type=float, default=DEFAULT_PINK_SEARCH_DISTANCE_RATIO)
    parser.add_argument("--pink-max-separation-error-ratio", type=float, default=DEFAULT_PINK_MAX_SEPARATION_ERROR_RATIO)
    parser.add_argument("--pink-roi-margin-ratio", type=float, default=DEFAULT_PINK_ROI_MARGIN_RATIO)
    parser.add_argument("--pink-preview-s-min", type=int, default=DEFAULT_PINK_PREVIEW_S_MIN)
    parser.add_argument("--pink-rim-contour-distance-ratio", type=float, default=DEFAULT_PINK_RIM_CONTOUR_DISTANCE_RATIO)
    parser.add_argument("--pink-along-edge-ratio", type=float, default=DEFAULT_PINK_ALONG_EDGE_RATIO)
    display = parser.add_mutually_exclusive_group()
    display.add_argument("--display", dest="display", action="store_true")
    display.add_argument("--no-display", dest="display", action="store_false")
    parser.set_defaults(display=True)
    parser.add_argument("--window-name", default="G2 Vision 205 v5 - Pink Markers")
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
    if not 0 <= args.pink_h_min < args.pink_h_max <= 179:
        raise ValueError("Pink hue range must satisfy 0 <= min < max <= 179")
    if not 0 <= args.pink_s_min <= 255 or not 0 <= args.pink_v_min <= 255:
        raise ValueError("Pink saturation/value thresholds must be in [0,255]")
    if not 0 < args.pink_min_area_ratio < args.pink_max_area_ratio < 1:
        raise ValueError("Pink area-ratio thresholds are invalid")
    if not 0 < args.pink_min_solidity <= 1:
        raise ValueError("Pink solidity threshold must be in (0,1]")
    if not 0 < args.pink_search_distance_ratio < 1:
        raise ValueError("Pink distance ratio must be in (0,1)")
    if not 0 < args.pink_max_separation_error_ratio < 1:
        raise ValueError("Pink separation ratio must be in (0,1)")
    if not 0 <= args.pink_roi_margin_ratio <= 0.3:
        raise ValueError("Pink bbox margin ratio must be in [0,0.3]")
    if not 0 <= args.pink_preview_s_min <= args.pink_s_min:
        raise ValueError("--pink-preview-s-min must be no greater than --pink-s-min")
    if not 0 < args.pink_rim_contour_distance_ratio < 0.5:
        raise ValueError("pink contour distance ratio invalid")
    if not 0 < args.pink_along_edge_ratio < 0.5:
        raise ValueError("pink along-edge ratio invalid")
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
    # 合成粉色标记：用 V2 的长边中点作为虚拟贴标位置。
    for angle in (-12.0, 0.0, 14.0):
        frame, detection = _synthetic_tray(angle, (220, 320))
        green, _, _ = detect_rim_references(frame, detection, 123, config)
        assert green.geometry_valid
        for p in (green.left_reference_px, green.right_reference_px):
            assert p is not None
            cv2.circle(frame, (int(round(p[0])), int(round(p[1]))), 8, (180, 60, 240), -1)
        success, _, pink_mask = detect_pink_markers(frame, detection, 123, config)
        assert success.geometry_valid and success.marker_valid, (angle, success.reject_reason)
        assert success.left_reference_px[0] < success.right_reference_px[0]
        assert pink_mask is not None and np.count_nonzero(pink_mask)>0
        # 屏蔽任意一个标记：不允许退回绿色点。
        missing_one = frame.copy()
        lp = green.left_reference_px
        cv2.circle(missing_one, (int(round(lp[0])), int(round(lp[1]))), 12, (45, 175, 65), -1)
        failure, _, _ = detect_pink_markers(missing_one, detection, 124, config)
        assert not failure.geometry_valid and failure.left_reference_px is None and failure.right_reference_px is None
        assert failure.green_geometry_valid
    # V5 HSV选区测量不需要 GDK 或打开 GUI，可在任何有 NumPy/OpenCV 的机器执行。
    preview_inspector = HSVInspector(config, Path.cwd())
    p = green.left_reference_px
    assert p is not None
    x, y = (int(round(v)) for v in p)
    preview_inspector.selection = (x-2, y-2, x+3, y+3)
    measured = preview_inspector.measure(frame, success)
    assert measured is not None and measured['pixels'] == 25
    assert 0 <= measured['hsv']['H']['median'] <= 179
    assert measured['strict_mask_pixels'] > 0
    print("SELF_TEST_PASS: V4 green/pink fail-closed regression; V5 HSV ROI/area read-only measurement")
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
        LOGGER.exception("205 v5 failed: %s", exc)
        raise SystemExit(1)
