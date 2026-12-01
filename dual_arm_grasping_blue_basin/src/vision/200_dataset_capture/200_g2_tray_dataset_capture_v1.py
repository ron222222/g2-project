#!/usr/bin/python3.10
# -*- coding: utf-8 -*-
"""200 - G2 tray dataset capture (read-only; no robot motion).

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
"""

from __future__ import annotations

import argparse
import csv
import json
import logging
import os
import re
import signal
import sys
import time
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Dict, Iterable, Optional, Sequence, Tuple

import cv2
import numpy as np

LOGGER = logging.getLogger("g2_vision_200")
PROGRAM = "200_g2_tray_dataset_capture_v1"
GDK_TARGET_VERSION = "4.1.5"
SOURCE_NAME = "g2_head_color"
DEFAULT_CAMERA_TIMEOUT_MS = 1000.0
DEFAULT_INIT_WAIT_S = 2.0
DEFAULT_RETRY_DELAY_S = 0.03
DEFAULT_BURST_COUNT = 10
DEFAULT_BURST_INTERVAL_S = 0.20
DEFAULT_JPEG_QUALITY = 95
DEFAULT_WINDOW_NAME = "G2 Vision 200 - Tray Dataset Capture"

_STOP_REQUESTED = False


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


def draw_overlay(
    frame: np.ndarray,
    stats: SessionStats,
    output_dir: Path,
    burst_count: int,
    burst_remaining: int,
    last_status: str,
) -> np.ndarray:
    """Draw UI only on a copy; the raw source frame is never modified."""

    canvas = frame.copy()
    height, width = canvas.shape[:2]
    panel_height = min(178, max(120, height // 3))
    overlay = canvas.copy()
    cv2.rectangle(overlay, (0, 0), (width, panel_height), (0, 0, 0), -1)
    cv2.addWeighted(overlay, 0.68, canvas, 0.32, 0.0, canvas)

    lines = [
        "200 G2 Tray Dataset Capture | READ ONLY / NO MOTION",
        f"Camera: Head Color | Saved: {stats.images_saved} "
        f"(tray {stats.tray_saved}, negative {stats.negative_saved})",
        f"[S] Save tray  [B] Burst {burst_count}  "
        "[N] Save negative  [Q/Esc] Quit",
        f"Burst remaining: {burst_remaining} | {last_status}",
        f"Output: {output_dir}",
    ]
    y = 28
    for index, text in enumerate(lines):
        scale = 0.62 if index < 4 else 0.46
        color = (0, 255, 255) if index == 0 else (235, 235, 235)
        cv2.putText(
            canvas,
            text[: max(40, int(width / 8))],
            (12, y),
            cv2.FONT_HERSHEY_SIMPLEX,
            scale,
            color,
            1 if index else 2,
            cv2.LINE_AA,
        )
        y += 31
    return canvas


def write_session_summary(
    output_dir: Path,
    stats: SessionStats,
    started_at_utc: str,
    ended_at_utc: str,
    args: argparse.Namespace,
) -> Path:
    """Write a small, non-destructive run summary next to the manifest."""

    summaries = output_dir.parent / "sessions"
    summaries.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    path = summaries / f"capture_session_{stamp}.json"
    payload = {
        "program": PROGRAM,
        "gdk_target_version": GDK_TARGET_VERSION,
        "safety_boundary": "READ_ONLY_NO_MOTION",
        "started_at_utc": started_at_utc,
        "ended_at_utc": ended_at_utc,
        "output_dir": str(output_dir),
        "settings": {
            "image_format": args.image_format,
            "jpeg_quality": args.jpeg_quality,
            "burst_count": args.burst_count,
            "burst_interval_s": args.burst_interval,
            "auto_interval_s": args.auto_interval,
        },
        "stats": asdict(stats),
    }
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    return path


def run_capture(args: argparse.Namespace) -> int:
    """Run read-only G2 Head Color acquisition and manual dataset capture."""

    try:
        import agibot_gdk
    except ImportError as exc:
        raise RuntimeError("agibot_gdk is not installed in /usr/bin/python3.10") from exc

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

    print("=" * 64)
    print("200 G2 Tray Dataset Capture")
    print("READ ONLY / NO MOTION")
    print("=" * 64)
    print("Camera: G2 Head Color")
    print(f"Output: {output_dir}")
    print("[S] Save tray | [B] Burst | [N] Save negative | [Q/Esc] Quit")

    try:
        result = agibot_gdk.gdk_init()
        if result != agibot_gdk.GDKRes.kSuccess:
            raise RuntimeError(f"GDK initialization failed: {result!r}")
        initialized = True
        camera = agibot_gdk.Camera([agibot_gdk.CameraType.kHeadColor])
        time.sleep(args.init_wait)
        LOGGER.info(
            "GDK target=%s; source=kHeadColor; read_only=True; motion_objects_created=False",
            GDK_TARGET_VERSION,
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
                output_dir, stats, started_at_utc, ended_at_utc, args
            )
            LOGGER.info("Session summary: %s", summary)
        except Exception as exc:
            LOGGER.warning("Unable to write session summary: %s", exc)
        LOGGER.info("Capture finished; stats=%s", asdict(stats))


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
    if args.no_display and args.auto_interval <= 0:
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
    return run_capture(args)


if __name__ == "__main__":
    signal.signal(signal.SIGINT, _signal_handler)
    signal.signal(signal.SIGTERM, _signal_handler)
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(130)
    except Exception as exc:
        LOGGER.exception("200 failed: %s", exc)
        raise SystemExit(1)
