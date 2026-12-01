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

The tray model path is never guessed. Supply --model or set
G2_TRAY_MODEL_PATH. The model must contain exactly one class named "tray"
unless --allow-extra-classes is explicitly used for a controlled migration.
"""

from __future__ import annotations

import argparse
import json
import logging
import os
import signal
import sys
import time
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, Dict, Iterable, Mapping, Optional, Sequence, Tuple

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

_STOP_REQUESTED = False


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
    """Resolve an explicitly configured model path; never guess one."""

    raw = cli_value or os.environ.get("G2_TRAY_MODEL_PATH")
    if not raw:
        raise RuntimeError(
            "Tray model path is required. Use --model /absolute/path/best.pt "
            "or set G2_TRAY_MODEL_PATH."
        )
    path = Path(raw).expanduser().resolve()
    if not path.is_file():
        raise RuntimeError(f"Tray model file does not exist: {path}")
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

    try:
        import agibot_gdk
    except ImportError as exc:
        raise RuntimeError("agibot_gdk is not installed in /usr/bin/python3.10") from exc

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
        help="Explicit tray YOLO .pt path; alternatively set G2_TRAY_MODEL_PATH.",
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
    parser.add_argument("--display", action="store_true")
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
