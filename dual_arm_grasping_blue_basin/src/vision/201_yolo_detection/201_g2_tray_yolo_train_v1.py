#!/usr/bin/python3.10
# -*- coding: utf-8 -*-
"""Train, validate, and publish the one-class G2 tray YOLO detector.

This is an offline ML program for stage 201. It never imports agibot_gdk and
cannot control the robot. The program consumes the validated ``prepared``
dataset created by ``201_g2_tray_dataset_prepare_v1.py``.

Commands
--------
preflight
    Validate the prepared dataset and runtime without loading a model.
train
    Train a candidate, run an explicit validation pass, and write a report.
validate
    Validate an existing candidate model and write/update its report.
publish
    Copy a validated candidate to ``models/tray/best.pt`` only after explicit
    metric thresholds are supplied and passed.

Publication is intentionally separate from training so that a newly trained
model cannot silently replace the detector used by the live 201 program.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import logging
import os
import platform
import shutil
import sys
from collections import Counter
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Dict, Iterable, List, Mapping, Optional, Sequence, Tuple

LOGGER = logging.getLogger("g2_tray_yolo_train")
PROGRAM = "201_g2_tray_yolo_train_v1"
CLASS_ID = 0
CLASS_NAME = "tray"
IMAGE_SUFFIXES = {".jpg", ".jpeg", ".png", ".bmp"}
DEFAULT_EPOCHS = 100
DEFAULT_IMGSZ = 640
DEFAULT_BATCH = 8
DEFAULT_PATIENCE = 30
DEFAULT_WORKERS = 4
DEFAULT_SEED = 201


@dataclass(frozen=True)
class DatasetInventory:
    train_images: int
    train_positive: int
    train_negative: int
    train_boxes: int
    val_images: int
    val_positive: int
    val_negative: int
    val_boxes: int
    duplicate_stems_across_splits: int
    errors: Tuple[str, ...]

    @property
    def ok(self) -> bool:
        return not self.errors


@dataclass(frozen=True)
class MetricSnapshot:
    map50: Optional[float]
    map50_95: Optional[float]
    precision: Optional[float]
    recall: Optional[float]
    fitness: Optional[float]
    raw: Mapping[str, object]


@dataclass(frozen=True)
class CandidateReport:
    program: str
    generated_at_utc: str
    status: str
    model_path: str
    model_sha256: str
    dataset_yaml: str
    dataset_sha256: str
    class_names: Mapping[str, str]
    metrics: Mapping[str, object]
    runtime: Mapping[str, object]
    training: Mapping[str, object]
    validation: Mapping[str, object]


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def discover_project_root(script_path: Path) -> Path:
    for candidate in [script_path.resolve().parent, *script_path.resolve().parents]:
        if (candidate / "src" / "vision").is_dir() and (candidate / "datasets").exists():
            return candidate
    try:
        return script_path.resolve().parents[3]
    except IndexError as exc:
        raise RuntimeError("Unable to discover project root; pass --project-root") from exc


def normalize_names(names: Any) -> Dict[int, str]:
    if isinstance(names, Mapping):
        return {int(key): str(value) for key, value in names.items()}
    if isinstance(names, Sequence) and not isinstance(names, (str, bytes, bytearray)):
        return {index: str(value) for index, value in enumerate(names)}
    raise RuntimeError(f"Unsupported model class metadata: {type(names).__name__}")


def require_tray_only_names(names: Mapping[int, str], source: str) -> None:
    expected = {CLASS_ID: CLASS_NAME}
    if dict(names) != expected:
        raise RuntimeError(f"{source} must contain exactly {expected!r}; found {dict(names)!r}")


def load_yaml(path: Path) -> Mapping[str, object]:
    try:
        import yaml
    except ImportError as exc:
        raise RuntimeError("PyYAML is required; install it in /usr/bin/python3.10") from exc
    with path.open("r", encoding="utf-8") as handle:
        data = yaml.safe_load(handle)
    if not isinstance(data, Mapping):
        raise RuntimeError(f"YAML root must be a mapping: {path}")
    return data


def resolve_dataset_yaml(args: argparse.Namespace) -> Path:
    path = args.dataset_yaml
    if path is None:
        path = args.project_root / "datasets" / "tray_yolo_v1" / "prepared" / "dataset.yaml"
    path = path.expanduser().resolve()
    if not path.is_file():
        raise RuntimeError(
            f"Prepared dataset YAML is missing: {path}. Complete annotation, run dataset "
            "validate, then run dataset split before training."
        )
    return path


def resolve_dataset_path(dataset_yaml: Path, data: Mapping[str, object]) -> Path:
    raw = data.get("path")
    if raw is None:
        return dataset_yaml.parent.resolve()
    path = Path(str(raw)).expanduser()
    if not path.is_absolute():
        path = dataset_yaml.parent / path
    return path.resolve()


def resolve_split_dir(dataset_path: Path, data: Mapping[str, object], split: str) -> Path:
    value = data.get(split)
    if not isinstance(value, str) or not value.strip():
        raise RuntimeError(f"dataset.yaml has no valid {split!r} entry")
    path = Path(value).expanduser()
    if not path.is_absolute():
        path = dataset_path / path
    return path.resolve()


def dataset_names(data: Mapping[str, object]) -> Dict[int, str]:
    names = data.get("names")
    if names is None:
        raise RuntimeError("dataset.yaml has no names mapping")
    return normalize_names(names)


def label_dir_for_image_dir(image_dir: Path) -> Path:
    parts = list(image_dir.parts)
    indexes = [index for index, value in enumerate(parts) if value == "images"]
    if not indexes:
        raise RuntimeError(f"Image path does not contain an 'images' directory: {image_dir}")
    index = indexes[-1]
    parts[index] = "labels"
    return Path(*parts)


def parse_label(path: Path) -> Tuple[int, List[str]]:
    box_count = 0
    errors: List[str] = []
    for line_number, line in enumerate(path.read_text(encoding="utf-8-sig").splitlines(), start=1):
        stripped = line.strip()
        if not stripped:
            continue
        fields = stripped.split()
        if len(fields) != 5:
            errors.append(f"{path.name}:{line_number}: expected 5 fields, got {len(fields)}")
            continue
        try:
            class_float = float(fields[0])
            class_id = int(class_float)
            values = [float(value) for value in fields[1:]]
        except ValueError:
            errors.append(f"{path.name}:{line_number}: non-numeric field")
            continue
        if class_float != class_id or class_id != CLASS_ID:
            errors.append(f"{path.name}:{line_number}: expected class id {CLASS_ID}")
        x, y, width, height = values
        if not all(0.0 <= value <= 1.0 for value in values):
            errors.append(f"{path.name}:{line_number}: coordinates must be normalized to [0,1]")
        if width <= 0 or height <= 0:
            errors.append(f"{path.name}:{line_number}: width/height must be positive")
        if x - width / 2 < -1e-6 or x + width / 2 > 1.0 + 1e-6:
            errors.append(f"{path.name}:{line_number}: box exceeds horizontal bounds")
        if y - height / 2 < -1e-6 or y + height / 2 > 1.0 + 1e-6:
            errors.append(f"{path.name}:{line_number}: box exceeds vertical bounds")
        box_count += 1
    return box_count, errors


def inspect_split(image_dir: Path, split_name: str) -> Tuple[Dict[str, int], set[str], List[str]]:
    errors: List[str] = []
    if not image_dir.is_dir():
        return {}, set(), [f"{split_name}: image directory is missing: {image_dir}"]
    label_dir = label_dir_for_image_dir(image_dir)
    if not label_dir.is_dir():
        return {}, set(), [f"{split_name}: label directory is missing: {label_dir}"]

    images = sorted(
        path for path in image_dir.iterdir() if path.is_file() and path.suffix.lower() in IMAGE_SUFFIXES
    )
    image_stems = {path.stem for path in images}
    label_files = {path.stem: path for path in label_dir.glob("*.txt") if path.is_file()}
    orphan_labels = sorted(set(label_files) - image_stems)
    for stem in orphan_labels:
        errors.append(f"{split_name}: orphan label with no image: {label_files[stem].name}")

    positive = 0
    negative = 0
    boxes = 0
    for image in images:
        label = label_dir / f"{image.stem}.txt"
        if not label.is_file():
            errors.append(f"{split_name}: missing label for {image.name}")
            continue
        count, label_errors = parse_label(label)
        errors.extend(f"{split_name}: {error}" for error in label_errors)
        if count == 0:
            negative += 1
        elif count == 1:
            positive += 1
            boxes += count
        else:
            errors.append(f"{split_name}: {label.name} contains {count} boxes; expected 0 or 1")
            positive += 1
            boxes += count

    return {
        "images": len(images),
        "positive": positive,
        "negative": negative,
        "boxes": boxes,
    }, image_stems, errors


def inspect_dataset(dataset_yaml: Path) -> DatasetInventory:
    data = load_yaml(dataset_yaml)
    require_tray_only_names(dataset_names(data), "dataset.yaml")
    dataset_path = resolve_dataset_path(dataset_yaml, data)
    train_dir = resolve_split_dir(dataset_path, data, "train")
    val_dir = resolve_split_dir(dataset_path, data, "val")
    train, train_stems, train_errors = inspect_split(train_dir, "train")
    val, val_stems, val_errors = inspect_split(val_dir, "val")
    overlap = sorted(train_stems & val_stems)
    errors = train_errors + val_errors
    if overlap:
        errors.append(
            f"train/val leakage: {len(overlap)} duplicate filename stem(s), e.g. {overlap[:5]}"
        )
    if train.get("images", 0) == 0:
        errors.append("train split is empty")
    if val.get("images", 0) == 0:
        errors.append("val split is empty")
    if train.get("positive", 0) == 0 or val.get("positive", 0) == 0:
        errors.append("both train and val must contain positive tray samples")
    if train.get("negative", 0) == 0 or val.get("negative", 0) == 0:
        errors.append("both train and val must contain negative samples")

    return DatasetInventory(
        train_images=train.get("images", 0),
        train_positive=train.get("positive", 0),
        train_negative=train.get("negative", 0),
        train_boxes=train.get("boxes", 0),
        val_images=val.get("images", 0),
        val_positive=val.get("positive", 0),
        val_negative=val.get("negative", 0),
        val_boxes=val.get("boxes", 0),
        duplicate_stems_across_splits=len(overlap),
        errors=tuple(errors),
    )


def runtime_info() -> Dict[str, object]:
    info: Dict[str, object] = {
        "python_executable": sys.executable,
        "python_version": platform.python_version(),
        "platform": platform.platform(),
        "program": PROGRAM,
        "safety_boundary": "OFFLINE_ML_ONLY_NO_GDK_NO_ROBOT_MOTION",
    }
    try:
        import torch

        info.update(
            {
                "torch_version": torch.__version__,
                "cuda_available": bool(torch.cuda.is_available()),
                "cuda_device_count": int(torch.cuda.device_count()),
                "cuda_devices": [
                    torch.cuda.get_device_name(index) for index in range(torch.cuda.device_count())
                ],
            }
        )
    except ImportError:
        info["torch_error"] = "torch is not installed"
    try:
        import ultralytics

        info["ultralytics_version"] = ultralytics.__version__
    except ImportError:
        info["ultralytics_error"] = "ultralytics is not installed"
    return info


def require_training_runtime() -> None:
    try:
        import torch  # noqa: F401
        import ultralytics  # noqa: F401
    except ImportError as exc:
        raise RuntimeError(
            "Training requires torch and ultralytics in /usr/bin/python3.10"
        ) from exc


def resolve_base_model(value: str, allow_download: bool) -> str:
    path = Path(value).expanduser()
    if path.is_file():
        return str(path.resolve())
    if path.is_absolute() or os.sep in value:
        raise RuntimeError(f"Base model file does not exist: {path}")
    if not allow_download:
        raise RuntimeError(
            f"Base model alias {value!r} may trigger a download. Supply a local .pt file or "
            "repeat with --allow-download."
        )
    return value


def import_yolo() -> Any:
    try:
        from ultralytics import YOLO
    except ImportError as exc:
        raise RuntimeError("ultralytics is not installed in /usr/bin/python3.10") from exc
    return YOLO


def scalar(value: Any) -> Optional[float]:
    if value is None:
        return None
    try:
        if hasattr(value, "item"):
            value = value.item()
        return float(value)
    except (TypeError, ValueError):
        return None


def json_value(value: Any) -> object:
    if value is None or isinstance(value, (bool, int, float, str)):
        return value
    converted = scalar(value)
    if converted is not None:
        return converted
    if isinstance(value, Mapping):
        return {str(key): json_value(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [json_value(item) for item in value]
    return str(value)


def extract_metrics(result: Any) -> MetricSnapshot:
    raw_source = getattr(result, "results_dict", None)
    raw: Dict[str, object] = {}
    if isinstance(raw_source, Mapping):
        raw = {str(key): json_value(value) for key, value in raw_source.items()}

    box = getattr(result, "box", None)
    map50 = scalar(getattr(box, "map50", None))
    map50_95 = scalar(getattr(box, "map", None))
    precision = scalar(getattr(box, "mp", None))
    recall = scalar(getattr(box, "mr", None))
    fitness = scalar(getattr(result, "fitness", None))

    def first_raw(*keys: str) -> Optional[float]:
        for key in keys:
            if key in raw:
                parsed = scalar(raw[key])
                if parsed is not None:
                    return parsed
        return None

    return MetricSnapshot(
        map50=map50 if map50 is not None else first_raw("metrics/mAP50(B)", "metrics/mAP50"),
        map50_95=(
            map50_95
            if map50_95 is not None
            else first_raw("metrics/mAP50-95(B)", "metrics/mAP50-95")
        ),
        precision=(
            precision
            if precision is not None
            else first_raw("metrics/precision(B)", "metrics/precision")
        ),
        recall=recall if recall is not None else first_raw("metrics/recall(B)", "metrics/recall"),
        fitness=fitness if fitness is not None else first_raw("fitness"),
        raw=raw,
    )


def metric_dict(metrics: MetricSnapshot) -> Dict[str, object]:
    return {
        "map50": metrics.map50,
        "map50_95": metrics.map50_95,
        "precision": metrics.precision,
        "recall": metrics.recall,
        "fitness": metrics.fitness,
        "raw": dict(metrics.raw),
    }


def trainer_save_dir(model: Any, train_result: Any) -> Path:
    candidates = [
        getattr(getattr(model, "trainer", None), "save_dir", None),
        getattr(train_result, "save_dir", None),
    ]
    for candidate in candidates:
        if candidate:
            return Path(str(candidate)).expanduser().resolve()
    raise RuntimeError("Ultralytics did not expose the training save directory")


def candidate_report_path(model_path: Path) -> Path:
    return model_path.with_name("candidate_report.json")


def write_json(path: Path, payload: Mapping[str, object]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    temporary.replace(path)


def validate_model(
    model_path: Path,
    dataset_yaml: Path,
    imgsz: int,
    batch: int,
    device: Optional[str],
    workers: int,
    plots: bool,
    project: Optional[Path] = None,
    name: Optional[str] = None,
) -> Tuple[Any, MetricSnapshot]:
    YOLO = import_yolo()
    model = YOLO(str(model_path))
    require_tray_only_names(normalize_names(model.names), "candidate model")
    kwargs: Dict[str, object] = {
        "data": str(dataset_yaml),
        "split": "val",
        "imgsz": imgsz,
        "batch": batch,
        "workers": workers,
        "plots": plots,
        "verbose": True,
    }
    if device:
        kwargs["device"] = device
    if project is not None:
        kwargs["project"] = str(project)
    if name:
        kwargs["name"] = name
    result = model.val(**kwargs)
    return model, extract_metrics(result)


def preflight(args: argparse.Namespace, print_result: bool = True) -> Tuple[Path, DatasetInventory]:
    dataset_yaml = resolve_dataset_yaml(args)
    inventory = inspect_dataset(dataset_yaml)
    payload = {
        "program": PROGRAM,
        "generated_at_utc": utc_now(),
        "status": "PASS" if inventory.ok else "FAIL",
        "dataset_yaml": str(dataset_yaml),
        "dataset_sha256": sha256_file(dataset_yaml),
        "dataset": asdict(inventory),
        "runtime": runtime_info(),
    }
    report = args.project_root / "artifacts" / "training" / "201_tray_yolo" / "preflight.json"
    write_json(report, payload)
    if print_result:
        print(json.dumps(payload, ensure_ascii=False, indent=2))
        print(f"preflight_report={report}")
    if not inventory.ok:
        raise RuntimeError(f"Dataset preflight failed with {len(inventory.errors)} error(s)")
    return dataset_yaml, inventory


def training_project(args: argparse.Namespace) -> Path:
    path = args.training_project
    if path is None:
        path = args.project_root / "artifacts" / "training" / "201_tray_yolo" / "runs"
    return path.expanduser().resolve()


def command_train(args: argparse.Namespace) -> int:
    dataset_yaml, inventory = preflight(args, print_result=False)
    require_training_runtime()
    base_model = resolve_base_model(args.base_model, args.allow_download)
    project = training_project(args)
    project.mkdir(parents=True, exist_ok=True)
    YOLO = import_yolo()
    model = YOLO(base_model)
    base_names = normalize_names(getattr(model, "names", {}))
    LOGGER.info("Base model=%s; pretrained classes=%s", base_model, base_names)

    train_kwargs: Dict[str, object] = {
        "data": str(dataset_yaml),
        "epochs": args.epochs,
        "imgsz": args.imgsz,
        "batch": args.batch,
        "patience": args.patience,
        "workers": args.workers,
        "seed": args.seed,
        "deterministic": True,
        "project": str(project),
        "name": args.name,
        "exist_ok": False,
        "plots": True,
        "verbose": True,
    }
    if args.device:
        train_kwargs["device"] = args.device
    if args.cache:
        train_kwargs["cache"] = args.cache
    if args.resume:
        train_kwargs["resume"] = True

    started = utc_now()
    train_result = model.train(**train_kwargs)
    save_dir = trainer_save_dir(model, train_result)
    best = save_dir / "weights" / "best.pt"
    if not best.is_file():
        raise RuntimeError(f"Training completed but best.pt is missing: {best}")

    _, metrics = validate_model(
        best,
        dataset_yaml,
        args.imgsz,
        args.batch,
        args.device,
        args.workers,
        True,
        project=save_dir,
        name="validation",
    )
    report = CandidateReport(
        program=PROGRAM,
        generated_at_utc=utc_now(),
        status="CANDIDATE_VALIDATED_NOT_PUBLISHED",
        model_path=str(best),
        model_sha256=sha256_file(best),
        dataset_yaml=str(dataset_yaml),
        dataset_sha256=sha256_file(dataset_yaml),
        class_names={str(CLASS_ID): CLASS_NAME},
        metrics=metric_dict(metrics),
        runtime=runtime_info(),
        training={
            "started_at_utc": started,
            "base_model": base_model,
            "save_dir": str(save_dir),
            "arguments": train_kwargs,
            "dataset_inventory": asdict(inventory),
        },
        validation={"split": "val", "completed_at_utc": utc_now()},
    )
    report_path = candidate_report_path(best)
    write_json(report_path, asdict(report))
    print(json.dumps(asdict(report), ensure_ascii=False, indent=2))
    print(f"candidate_best={best}")
    print(f"candidate_report={report_path}")
    print("Candidate is NOT published. Review metrics and use the publish command with thresholds.")
    return 0


def resolve_candidate(value: Path) -> Path:
    path = value.expanduser().resolve()
    if not path.is_file():
        raise RuntimeError(f"Candidate model is missing: {path}")
    if path.suffix.lower() != ".pt":
        raise RuntimeError(f"Candidate model must be a .pt file: {path}")
    return path


def command_validate(args: argparse.Namespace) -> int:
    dataset_yaml, inventory = preflight(args, print_result=False)
    require_training_runtime()
    candidate = resolve_candidate(args.candidate)
    project = candidate.parent.parent / "validation"
    _, metrics = validate_model(
        candidate,
        dataset_yaml,
        args.imgsz,
        args.batch,
        args.device,
        args.workers,
        True,
        project=project,
        name="val",
    )
    report = CandidateReport(
        program=PROGRAM,
        generated_at_utc=utc_now(),
        status="CANDIDATE_VALIDATED_NOT_PUBLISHED",
        model_path=str(candidate),
        model_sha256=sha256_file(candidate),
        dataset_yaml=str(dataset_yaml),
        dataset_sha256=sha256_file(dataset_yaml),
        class_names={str(CLASS_ID): CLASS_NAME},
        metrics=metric_dict(metrics),
        runtime=runtime_info(),
        training={"source": "existing_candidate", "dataset_inventory": asdict(inventory)},
        validation={"split": "val", "completed_at_utc": utc_now()},
    )
    report_path = candidate_report_path(candidate)
    write_json(report_path, asdict(report))
    print(json.dumps(asdict(report), ensure_ascii=False, indent=2))
    print(f"candidate_report={report_path}")
    return 0


def load_candidate_report(candidate: Path) -> Mapping[str, object]:
    path = candidate_report_path(candidate)
    if not path.is_file():
        raise RuntimeError(f"Candidate report is missing: {path}; run validate first")
    data = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(data, Mapping):
        raise RuntimeError(f"Candidate report has invalid structure: {path}")
    expected_hash = str(data.get("model_sha256", ""))
    actual_hash = sha256_file(candidate)
    if expected_hash != actual_hash:
        raise RuntimeError("Candidate model hash does not match its validation report")
    names = data.get("class_names")
    if not isinstance(names, Mapping) or {str(k): str(v) for k, v in names.items()} != {"0": "tray"}:
        raise RuntimeError(f"Candidate report class contract is invalid: {names!r}")
    return data


def required_metric(metrics: Mapping[str, object], key: str) -> float:
    value = scalar(metrics.get(key))
    if value is None:
        raise RuntimeError(f"Validation report has no numeric {key}")
    return value


def atomic_copy(source: Path, destination: Path) -> None:
    destination.parent.mkdir(parents=True, exist_ok=True)
    temporary = destination.with_suffix(destination.suffix + ".tmp")
    shutil.copy2(source, temporary)
    temporary.replace(destination)


def command_publish(args: argparse.Namespace) -> int:
    candidate = resolve_candidate(args.candidate)
    report = load_candidate_report(candidate)
    metrics_raw = report.get("metrics")
    if not isinstance(metrics_raw, Mapping):
        raise RuntimeError("Candidate report has no metrics mapping")
    actual = {
        "map50": required_metric(metrics_raw, "map50"),
        "map50_95": required_metric(metrics_raw, "map50_95"),
        "precision": required_metric(metrics_raw, "precision"),
        "recall": required_metric(metrics_raw, "recall"),
    }
    required = {
        "map50": args.min_map50,
        "map50_95": args.min_map50_95,
        "precision": args.min_precision,
        "recall": args.min_recall,
    }
    failures = [
        f"{key}={actual[key]:.6f} < required {threshold:.6f}"
        for key, threshold in required.items()
        if actual[key] < threshold
    ]
    if failures:
        raise RuntimeError("Candidate did not meet publication thresholds: " + "; ".join(failures))

    destination = args.destination
    if destination is None:
        destination = (
            args.project_root
            / "src"
            / "vision"
            / "201_yolo_detection"
            / "models"
            / "tray"
            / "best.pt"
        )
    destination = destination.expanduser().resolve()
    metadata_path = destination.with_name("best.metadata.json")
    if destination.exists() and not args.force:
        raise RuntimeError(f"Published model already exists: {destination}; use --force to replace")

    previous_hash = sha256_file(destination) if destination.is_file() else None
    atomic_copy(candidate, destination)
    publication = {
        "program": PROGRAM,
        "published_at_utc": utc_now(),
        "status": "PUBLISHED_FOR_201_LIVE_VALIDATION",
        "source_candidate": str(candidate),
        "source_candidate_report": str(candidate_report_path(candidate)),
        "destination": str(destination),
        "model_sha256": sha256_file(destination),
        "previous_model_sha256": previous_hash,
        "class_names": {"0": "tray"},
        "metrics": actual,
        "required_thresholds": required,
        "note": "Publication does not mean G2 live detection is VERIFIED.",
    }
    write_json(metadata_path, publication)
    print(json.dumps(publication, ensure_ascii=False, indent=2))
    print(f"published_model={destination}")
    print(f"publication_metadata={metadata_path}")
    return 0


def add_common(parser: argparse.ArgumentParser, default_root: Path) -> None:
    parser.add_argument("--project-root", type=Path, default=default_root)
    parser.add_argument("--dataset-yaml", type=Path)
    parser.add_argument("--log-level", choices=("DEBUG", "INFO", "WARNING", "ERROR"), default="INFO")


def add_validation_runtime(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--imgsz", type=int, default=DEFAULT_IMGSZ)
    parser.add_argument("--batch", type=int, default=DEFAULT_BATCH)
    parser.add_argument("--workers", type=int, default=DEFAULT_WORKERS)
    parser.add_argument("--device", help="Ultralytics device, e.g. 0 or cpu.")


def build_parser(default_root: Path) -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Train, validate, and explicitly publish the G2 tray YOLO detector."
    )
    commands = parser.add_subparsers(dest="command", required=True)

    pre = commands.add_parser("preflight", help="Validate prepared dataset and runtime.")
    add_common(pre, default_root)

    train = commands.add_parser("train", help="Train and validate a candidate; never auto-publish.")
    add_common(train, default_root)
    add_validation_runtime(train)
    train.add_argument("--base-model", required=True, help="Local .pt path or an alias with --allow-download.")
    train.add_argument("--allow-download", action="store_true")
    train.add_argument("--epochs", type=int, default=DEFAULT_EPOCHS)
    train.add_argument("--patience", type=int, default=DEFAULT_PATIENCE)
    train.add_argument("--seed", type=int, default=DEFAULT_SEED)
    train.add_argument("--cache", choices=("ram", "disk"))
    train.add_argument("--resume", action="store_true")
    train.add_argument("--name", default="tray_detector")
    train.add_argument("--training-project", type=Path)

    validate = commands.add_parser("validate", help="Validate an existing candidate model.")
    add_common(validate, default_root)
    add_validation_runtime(validate)
    validate.add_argument("--candidate", type=Path, required=True)

    publish = commands.add_parser("publish", help="Publish a validated candidate after metric gates.")
    add_common(publish, default_root)
    publish.add_argument("--candidate", type=Path, required=True)
    publish.add_argument("--min-map50", type=float, required=True)
    publish.add_argument("--min-map50-95", type=float, required=True)
    publish.add_argument("--min-precision", type=float, required=True)
    publish.add_argument("--min-recall", type=float, required=True)
    publish.add_argument("--destination", type=Path)
    publish.add_argument("--force", action="store_true")
    return parser


def normalize_args(args: argparse.Namespace) -> None:
    args.project_root = args.project_root.expanduser().resolve()
    if args.dataset_yaml is not None:
        args.dataset_yaml = args.dataset_yaml.expanduser().resolve()
    for name in ("epochs", "patience", "imgsz", "batch", "workers"):
        if hasattr(args, name) and getattr(args, name) < (0 if name in {"patience", "workers"} else 1):
            raise ValueError(f"--{name.replace('_', '-')} has an invalid value")
    for name in ("min_map50", "min_map50_95", "min_precision", "min_recall"):
        if hasattr(args, name):
            value = getattr(args, name)
            if not 0.0 <= value <= 1.0:
                raise ValueError(f"--{name.replace('_', '-')} must be in [0,1]")


def main(argv: Optional[Iterable[str]] = None) -> int:
    default_root = discover_project_root(Path(__file__))
    parser = build_parser(default_root)
    args = parser.parse_args(list(argv) if argv is not None else None)
    logging.basicConfig(
        level=getattr(logging, args.log_level),
        format="%(asctime)s %(levelname)s %(name)s: %(message)s",
        stream=sys.stderr,
    )
    normalize_args(args)
    LOGGER.info("Program=%s", PROGRAM)
    LOGGER.info("Safety boundary=OFFLINE ML ONLY; NO GDK; NO ROBOT MOTION")
    if args.command == "preflight":
        preflight(args)
        return 0
    if args.command == "train":
        return command_train(args)
    if args.command == "validate":
        return command_validate(args)
    if args.command == "publish":
        return command_publish(args)
    parser.error(f"Unknown command: {args.command}")
    return 2


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(130)
    except Exception as exc:
        LOGGER.exception("201 tray YOLO training failed: %s", exc)
        raise SystemExit(1)
