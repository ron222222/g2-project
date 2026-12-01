#!/usr/bin/python3.10
# -*- coding: utf-8 -*-
"""Prepare and validate the one-class G2 tray YOLO detection dataset.

This is the step after ``200_g2_tray_dataset_capture_v2.py`` and before model
training.  It is an offline filesystem tool: it does not import agibot_gdk,
does not connect to G2, and cannot issue any motion command.

Workflow
--------
1. ``stage`` copies raw images into an annotation workspace, creates empty
   labels only for confirmed negative images, and writes an annotation manifest.
2. A human draws one axis-aligned YOLO detection box around the tray in every
   positive image.  Positive labels use: ``0 x_center y_center width height``.
3. ``validate`` excludes positive Tray images whose label file is absent.  It
   still rejects an existing but empty/invalid positive label, a non-empty
   negative label, wrong classes, malformed boxes, and out-of-range normalized
   coordinates.
4. ``split`` uses only valid labeled Tray positives plus valid Negative images,
   then creates deterministic, temporally grouped train/validation sets and
   ``dataset.yaml``. Excluded unlabeled Tray images are never converted into
   negatives. Near-duplicate burst frames stay in the same split.

The raw capture directory is never modified.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import logging
import os
import shutil
import sys
from collections import Counter
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Dict, Iterable, List, Mapping, Optional, Sequence, Tuple

LOGGER = logging.getLogger("g2_tray_dataset_prepare")
PROGRAM = "201_g2_tray_dataset_prepare_v1"
CLASS_ID = 0
CLASS_NAME = "tray"
IMAGE_SUFFIXES = {".jpg", ".jpeg", ".png", ".bmp"}
DEFAULT_VAL_RATIO = 0.20
DEFAULT_SEED = 201
DEFAULT_GROUP_GAP_S = 0.75


@dataclass(frozen=True)
class Sample:
    filename: str
    sample_kind: str
    capture_mode: str
    frame_timestamp_ns: int
    width: int
    height: int
    source: str

    @property
    def is_negative(self) -> bool:
        return self.sample_kind == "negative"


@dataclass
class ValidationIssue:
    severity: str
    filename: str
    code: str
    detail: str


@dataclass
class ValidationSummary:
    total_images: int
    positive_images: int
    negative_images: int
    valid_positive_labels: int
    valid_negative_labels: int
    excluded_missing_positive_labels: int
    box_count: int
    issues: List[ValidationIssue]

    @property
    def ok(self) -> bool:
        return not any(issue.severity == "ERROR" for issue in self.issues)

    def to_dict(self) -> Dict[str, object]:
        result = asdict(self)
        result["ok"] = self.ok
        result["error_count"] = sum(i.severity == "ERROR" for i in self.issues)
        result["warning_count"] = sum(i.severity == "WARNING" for i in self.issues)
        return result


def discover_project_root(script_path: Path) -> Path:
    """Find the project root by its expected directories."""

    for candidate in [script_path.resolve().parent, *script_path.resolve().parents]:
        if (candidate / "src" / "vision").is_dir() and (candidate / "datasets").exists():
            return candidate
    # Stable fallback for this script's intended repository location.
    try:
        return script_path.resolve().parents[3]
    except IndexError as exc:
        raise RuntimeError("Unable to discover project root; pass --project-root") from exc


def clean_cell(value: Optional[str]) -> str:
    return (value or "").strip().replace("\\_", "_")


def infer_sample_kind(filename: str) -> str:
    lowered = filename.lower()
    if lowered.startswith("negative_"):
        return "negative"
    if lowered.startswith("tray_"):
        return "tray"
    raise ValueError(f"Cannot infer sample kind from filename: {filename}")


def parse_int(value: Optional[str], default: int = 0) -> int:
    text = clean_cell(value)
    return int(text) if text else default


def read_capture_manifest(path: Path) -> Dict[str, Sample]:
    """Read the capture manifest and enforce one unique row per filename."""

    if not path.is_file():
        raise RuntimeError(f"Capture manifest is missing: {path}")
    rows: Dict[str, Sample] = {}
    with path.open("r", encoding="utf-8-sig", newline="") as handle:
        reader = csv.DictReader(handle)
        if reader.fieldnames is None:
            raise RuntimeError(f"Capture manifest has no header: {path}")
        normalized = [clean_cell(name) for name in reader.fieldnames]
        reader.fieldnames = normalized
        required = {"filename", "sample_kind", "capture_mode", "frame_timestamp_ns"}
        missing = sorted(required.difference(normalized))
        if missing:
            raise RuntimeError(f"Capture manifest is missing columns: {missing}")
        for line_number, raw in enumerate(reader, start=2):
            row = {clean_cell(key): clean_cell(value) for key, value in raw.items() if key is not None}
            filename = row.get("filename", "")
            if not filename:
                continue
            kind = row.get("sample_kind", "").lower() or infer_sample_kind(filename)
            if kind not in {"tray", "negative"}:
                raise RuntimeError(
                    f"Manifest line {line_number}: unsupported sample_kind={kind!r}"
                )
            sample = Sample(
                filename=filename,
                sample_kind=kind,
                capture_mode=row.get("capture_mode", "unknown") or "unknown",
                frame_timestamp_ns=parse_int(row.get("frame_timestamp_ns")),
                width=parse_int(row.get("width")),
                height=parse_int(row.get("height")),
                source=row.get("source", "g2_head_color") or "g2_head_color",
            )
            if filename in rows:
                raise RuntimeError(f"Duplicate filename in capture manifest: {filename}")
            rows[filename] = sample
    if not rows:
        raise RuntimeError(f"Capture manifest contains no samples: {path}")
    return rows


def list_raw_images(raw_images: Path) -> Dict[str, Path]:
    if not raw_images.is_dir():
        raise RuntimeError(f"Raw image directory is missing: {raw_images}")
    images = {
        path.name: path
        for path in sorted(raw_images.iterdir())
        if path.is_file() and path.suffix.lower() in IMAGE_SUFFIXES
    }
    if not images:
        raise RuntimeError(f"No supported images found in: {raw_images}")
    return images


def reconcile_samples(
    manifest: Mapping[str, Sample], images: Mapping[str, Path], strict: bool
) -> Tuple[List[Sample], List[ValidationIssue]]:
    """Join manifest and image inventory, surfacing synchronization gaps."""

    issues: List[ValidationIssue] = []
    samples: List[Sample] = []
    manifest_names = set(manifest)
    image_names = set(images)

    for name in sorted(manifest_names - image_names):
        issues.append(
            ValidationIssue("ERROR", name, "MANIFEST_IMAGE_MISSING", "Manifest row has no image file")
        )
    for name in sorted(image_names - manifest_names):
        severity = "ERROR" if strict else "WARNING"
        issues.append(
            ValidationIssue(severity, name, "IMAGE_MANIFEST_MISSING", "Image has no manifest row")
        )

    for name in sorted(image_names & manifest_names):
        sample = manifest[name]
        inferred = infer_sample_kind(name)
        if inferred != sample.sample_kind:
            issues.append(
                ValidationIssue(
                    "ERROR",
                    name,
                    "KIND_MISMATCH",
                    f"filename implies {inferred!r}, manifest says {sample.sample_kind!r}",
                )
            )
        samples.append(sample)

    if not strict:
        for name in sorted(image_names - manifest_names):
            samples.append(
                Sample(
                    filename=name,
                    sample_kind=infer_sample_kind(name),
                    capture_mode="unknown",
                    frame_timestamp_ns=0,
                    width=0,
                    height=0,
                    source="g2_head_color",
                )
            )
    return sorted(samples, key=lambda sample: sample.filename), issues


def file_sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def transfer_file(source: Path, target: Path, mode: str, force: bool) -> None:
    target.parent.mkdir(parents=True, exist_ok=True)
    if target.exists():
        if source.stat().st_size == target.stat().st_size and file_sha256(source) == file_sha256(target):
            return
        if not force:
            raise RuntimeError(f"Target exists with different content: {target}")
        target.unlink()
    if mode == "copy":
        shutil.copy2(source, target)
    elif mode == "hardlink":
        os.link(source, target)
    elif mode == "symlink":
        target.symlink_to(source.resolve())
    else:
        raise ValueError(f"Unsupported transfer mode: {mode}")


def write_csv(path: Path, rows: Sequence[Mapping[str, object]], fieldnames: Sequence[str]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)


def stage_dataset(args: argparse.Namespace) -> int:
    paths = dataset_paths(args.dataset_root)
    manifest = read_capture_manifest(paths["capture_manifest"])
    images = list_raw_images(paths["raw_images"])
    samples, issues = reconcile_samples(manifest, images, args.strict_manifest)
    errors = [issue for issue in issues if issue.severity == "ERROR"]
    if errors:
        write_report(paths["report"], "stage_failed", samples, issues, {})
        raise RuntimeError(
            f"Raw dataset reconciliation failed with {len(errors)} error(s); see {paths['report']}"
        )

    paths["annotation_images"].mkdir(parents=True, exist_ok=True)
    paths["annotation_labels"].mkdir(parents=True, exist_ok=True)
    rows: List[Mapping[str, object]] = []
    for sample in samples:
        source = images[sample.filename]
        target = paths["annotation_images"] / sample.filename
        transfer_file(source, target, args.transfer, args.force)
        label = paths["annotation_labels"] / f"{Path(sample.filename).stem}.txt"
        if sample.is_negative:
            if label.exists() and label.stat().st_size > 0 and not args.force:
                raise RuntimeError(f"Negative sample has a non-empty label: {label}")
            label.write_text("", encoding="utf-8")
            annotation_status = "NEGATIVE_READY"
        else:
            annotation_status = "ANNOTATE_TRAY" if not label.exists() else "LABEL_PRESENT"
        rows.append(
            {
                "filename": sample.filename,
                "sample_kind": sample.sample_kind,
                "capture_mode": sample.capture_mode,
                "frame_timestamp_ns": sample.frame_timestamp_ns,
                "annotation_status": annotation_status,
                "label_filename": label.name,
            }
        )

    (paths["annotation"] / "classes.txt").write_text(f"{CLASS_NAME}\n", encoding="utf-8")
    write_csv(
        paths["annotation_manifest"],
        rows,
        (
            "filename",
            "sample_kind",
            "capture_mode",
            "frame_timestamp_ns",
            "annotation_status",
            "label_filename",
        ),
    )
    write_annotation_readme(paths["annotation"])
    write_report(
        paths["report"],
        "staged",
        samples,
        issues,
        {
            "transfer_mode": args.transfer,
            "annotation_directory": str(paths["annotation"]),
            "next_step": "Annotate every tray image, then run validate and split.",
        },
    )
    counts = Counter(sample.sample_kind for sample in samples)
    print(f"STAGE_OK total={len(samples)} tray={counts['tray']} negative={counts['negative']}")
    print(f"annotation_images={paths['annotation_images']}")
    print(f"annotation_labels={paths['annotation_labels']}")
    print("Next: annotate tray images, then run: validate")
    return 0


def parse_yolo_label(path: Path) -> Tuple[List[Tuple[int, float, float, float, float]], List[str]]:
    boxes: List[Tuple[int, float, float, float, float]] = []
    errors: List[str] = []
    for line_number, line in enumerate(path.read_text(encoding="utf-8-sig").splitlines(), start=1):
        stripped = line.strip()
        if not stripped:
            continue
        fields = stripped.split()
        if len(fields) != 5:
            errors.append(f"line {line_number}: expected 5 fields, got {len(fields)}")
            continue
        try:
            class_id_float = float(fields[0])
            class_id = int(class_id_float)
            values = tuple(float(value) for value in fields[1:])
        except ValueError:
            errors.append(f"line {line_number}: non-numeric field")
            continue
        if class_id_float != class_id:
            errors.append(f"line {line_number}: class id is not an integer")
            continue
        x, y, width, height = values
        if class_id != CLASS_ID:
            errors.append(f"line {line_number}: class id {class_id} is not {CLASS_ID}")
        if not all(0.0 <= value <= 1.0 for value in values):
            errors.append(f"line {line_number}: normalized coordinates must be in [0,1]")
        if width <= 0.0 or height <= 0.0:
            errors.append(f"line {line_number}: width and height must be positive")
        if x - width / 2 < -1e-6 or x + width / 2 > 1.0 + 1e-6:
            errors.append(f"line {line_number}: box exceeds horizontal image bounds")
        if y - height / 2 < -1e-6 or y + height / 2 > 1.0 + 1e-6:
            errors.append(f"line {line_number}: box exceeds vertical image bounds")
        boxes.append((class_id, x, y, width, height))
    return boxes, errors


def validate_dataset(args: argparse.Namespace, quiet: bool = False) -> ValidationSummary:
    paths = dataset_paths(args.dataset_root)
    manifest = read_capture_manifest(paths["capture_manifest"])
    images = list_raw_images(paths["annotation_images"])
    samples, issues = reconcile_samples(manifest, images, args.strict_manifest)

    valid_positive = 0
    valid_negative = 0
    excluded_missing_positive = 0
    box_count = 0
    for sample in samples:
        label = paths["annotation_labels"] / f"{Path(sample.filename).stem}.txt"
        if not label.is_file():
            if sample.is_negative:
                issues.append(
                    ValidationIssue(
                        "ERROR",
                        sample.filename,
                        "NEGATIVE_LABEL_MISSING",
                        f"Negative sample must have an empty label file: {label.name}",
                    )
                )
            else:
                excluded_missing_positive += 1
                issues.append(
                    ValidationIssue(
                        "WARNING",
                        sample.filename,
                        "TRAY_EXCLUDED_LABEL_MISSING",
                        f"Tray sample is excluded because {label.name} is missing",
                    )
                )
            continue
        boxes, label_errors = parse_yolo_label(label)
        for detail in label_errors:
            issues.append(ValidationIssue("ERROR", sample.filename, "LABEL_INVALID", detail))
        if sample.is_negative:
            if boxes:
                issues.append(
                    ValidationIssue(
                        "ERROR",
                        sample.filename,
                        "NEGATIVE_HAS_BOX",
                        f"Negative image contains {len(boxes)} box(es)",
                    )
                )
            elif not label_errors:
                valid_negative += 1
        else:
            if not boxes:
                issues.append(
                    ValidationIssue(
                        "ERROR", sample.filename, "TRAY_LABEL_EMPTY", "Tray image needs one box"
                    )
                )
            elif len(boxes) != 1:
                issues.append(
                    ValidationIssue(
                        "ERROR",
                        sample.filename,
                        "TRAY_BOX_COUNT",
                        f"Expected one tray box, got {len(boxes)}",
                    )
                )
            elif not label_errors:
                valid_positive += 1
                box_count += 1

    summary = ValidationSummary(
        total_images=len(samples),
        positive_images=sum(not sample.is_negative for sample in samples),
        negative_images=sum(sample.is_negative for sample in samples),
        valid_positive_labels=valid_positive,
        valid_negative_labels=valid_negative,
        excluded_missing_positive_labels=excluded_missing_positive,
        box_count=box_count,
        issues=issues,
    )
    write_report(paths["report"], "validation", samples, issues, summary.to_dict())
    if not quiet:
        print(json.dumps(summary.to_dict(), ensure_ascii=False, indent=2))
        print(f"report={paths['report']}")
    return summary


def temporal_groups(samples: Sequence[Sample], gap_s: float) -> List[List[Sample]]:
    """Keep adjacent burst frames of the same kind in one split group."""

    gap_ns = int(gap_s * 1_000_000_000)
    ordered = sorted(samples, key=lambda s: (s.frame_timestamp_ns or 2**63, s.filename))
    groups: List[List[Sample]] = []
    for sample in ordered:
        if not groups:
            groups.append([sample])
            continue
        previous = groups[-1][-1]
        same_kind = previous.sample_kind == sample.sample_kind
        timestamps_valid = previous.frame_timestamp_ns > 0 and sample.frame_timestamp_ns > 0
        near = timestamps_valid and sample.frame_timestamp_ns - previous.frame_timestamp_ns <= gap_ns
        if same_kind and near:
            groups[-1].append(sample)
        else:
            groups.append([sample])
    return groups


def stable_rank(seed: int, group: Sequence[Sample]) -> str:
    joined = "|".join(sample.filename for sample in group)
    return hashlib.sha256(f"{seed}|{joined}".encode("utf-8")).hexdigest()


def choose_validation_groups(
    groups: Sequence[Sequence[Sample]], val_ratio: float, seed: int
) -> Tuple[List[Sequence[Sample]], List[Sequence[Sample]]]:
    """Select whole temporal groups while approximately stratifying by kind."""

    train: List[Sequence[Sample]] = []
    val: List[Sequence[Sample]] = []
    kinds = sorted({group[0].sample_kind for group in groups})
    for kind in kinds:
        kind_groups = [group for group in groups if group[0].sample_kind == kind]
        ranked = sorted(kind_groups, key=lambda group: stable_rank(seed, group))
        total = sum(len(group) for group in ranked)
        target = max(1, round(total * val_ratio)) if len(ranked) > 1 else 0
        selected: List[Sequence[Sample]] = []
        selected_count = 0
        for group in ranked:
            before = abs(selected_count - target)
            after = abs(selected_count + len(group) - target)
            if after < before or not selected:
                selected.append(group)
                selected_count += len(group)
        if len(selected) == len(ranked) and len(ranked) > 1:
            selected.pop()
        selected_ids = {id(group) for group in selected}
        val.extend(selected)
        train.extend(group for group in ranked if id(group) not in selected_ids)
    return train, val


def flatten(groups: Sequence[Sequence[Sample]]) -> List[Sample]:
    return [sample for group in groups for sample in group]


def reset_directory(path: Path, force: bool) -> None:
    if path.exists():
        if not force:
            raise RuntimeError(f"Prepared dataset already exists: {path}; use --force to rebuild")
        shutil.rmtree(path)
    path.mkdir(parents=True, exist_ok=True)


def split_dataset(args: argparse.Namespace) -> int:
    summary = validate_dataset(args, quiet=True)
    paths = dataset_paths(args.dataset_root)
    if not summary.ok:
        raise RuntimeError(
            f"Dataset validation failed with {len(summary.issues)} issue(s); see {paths['report']}"
        )
    manifest = read_capture_manifest(paths["capture_manifest"])
    images = list_raw_images(paths["annotation_images"])
    samples, issues = reconcile_samples(manifest, images, args.strict_manifest)
    if any(issue.severity == "ERROR" for issue in issues):
        raise RuntimeError("Cannot split because manifest/image reconciliation failed")

    # Only an absent Tray label is excludable.  A missing Negative label and any
    # existing malformed/empty label have already made validation fail above.
    eligible_samples: List[Sample] = []
    excluded_samples: List[Sample] = []
    for sample in samples:
        label = paths["annotation_labels"] / f"{Path(sample.filename).stem}.txt"
        if not sample.is_negative and not label.is_file():
            excluded_samples.append(sample)
            continue
        eligible_samples.append(sample)

    if len(excluded_samples) != summary.excluded_missing_positive_labels:
        raise RuntimeError(
            "Excluded Tray count changed between validation and split; dataset was modified concurrently"
        )
    if not eligible_samples:
        raise RuntimeError("No eligible labeled samples remain after excluding unlabeled Tray images")

    groups = temporal_groups(eligible_samples, args.group_gap_s)
    train_groups, val_groups = choose_validation_groups(groups, args.val_ratio, args.seed)
    train_samples = sorted(flatten(train_groups), key=lambda sample: sample.filename)
    val_samples = sorted(flatten(val_groups), key=lambda sample: sample.filename)
    if not train_samples or not val_samples:
        raise RuntimeError("Train/validation split produced an empty split")

    prepared = paths["prepared"]
    reset_directory(prepared, args.force)
    rows: List[Mapping[str, object]] = []
    for split_name, split_samples in (("train", train_samples), ("val", val_samples)):
        image_dir = prepared / "images" / split_name
        label_dir = prepared / "labels" / split_name
        image_dir.mkdir(parents=True, exist_ok=True)
        label_dir.mkdir(parents=True, exist_ok=True)
        for sample in split_samples:
            source_image = paths["annotation_images"] / sample.filename
            source_label = paths["annotation_labels"] / f"{Path(sample.filename).stem}.txt"
            transfer_file(source_image, image_dir / source_image.name, args.transfer, False)
            transfer_file(source_label, label_dir / source_label.name, args.transfer, False)
            rows.append(
                {
                    "filename": sample.filename,
                    "sample_kind": sample.sample_kind,
                    "capture_mode": sample.capture_mode,
                    "frame_timestamp_ns": sample.frame_timestamp_ns,
                    "split": split_name,
                }
            )

    yaml_path = prepared / "dataset.yaml"
    yaml_text = (
        f"path: {prepared.resolve()}\n"
        "train: images/train\n"
        "val: images/val\n"
        "names:\n"
        f"  {CLASS_ID}: {CLASS_NAME}\n"
    )
    yaml_path.write_text(yaml_text, encoding="utf-8")
    write_csv(
        prepared / "split_manifest.csv",
        rows,
        ("filename", "sample_kind", "capture_mode", "frame_timestamp_ns", "split"),
    )
    metadata = {
        "program": PROGRAM,
        "created_at_utc": datetime.now(timezone.utc).isoformat(),
        "class_names": {str(CLASS_ID): CLASS_NAME},
        "seed": args.seed,
        "val_ratio_requested": args.val_ratio,
        "group_gap_s": args.group_gap_s,
        "temporal_group_count": len(groups),
        "eligible": split_counts(eligible_samples),
        "excluded": {
            "total": len(excluded_samples),
            "tray_missing_label": len(excluded_samples),
            "negative": 0,
        },
        "excluded_filenames": [sample.filename for sample in excluded_samples],
        "train": split_counts(train_samples),
        "val": split_counts(val_samples),
        "raw_is_immutable": True,
    }
    (prepared / "split_metadata.json").write_text(
        json.dumps(metadata, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    exclusion_issues = [
        ValidationIssue(
            "WARNING",
            sample.filename,
            "TRAY_EXCLUDED_LABEL_MISSING",
            "Excluded from train/validation split; sample remains a Tray positive and is not a Negative",
        )
        for sample in excluded_samples
    ]
    write_report(paths["report"], "split_complete", samples, exclusion_issues, metadata)
    print("SPLIT_OK")
    print(json.dumps(metadata, ensure_ascii=False, indent=2))
    print(f"dataset_yaml={yaml_path}")
    print("Next: train a one-class YOLO detect model only after reviewing split previews.")
    return 0


def split_counts(samples: Sequence[Sample]) -> Dict[str, int]:
    counts = Counter(sample.sample_kind for sample in samples)
    return {"total": len(samples), "tray": counts["tray"], "negative": counts["negative"]}


def dataset_paths(root: Path) -> Dict[str, Path]:
    root = root.resolve()
    return {
        "root": root,
        "raw": root / "raw",
        "raw_images": root / "raw" / "images",
        "capture_manifest": root / "raw" / "capture_manifest.csv",
        "annotation": root / "annotation",
        "annotation_images": root / "annotation" / "images",
        "annotation_labels": root / "annotation" / "labels",
        "annotation_manifest": root / "annotation" / "annotation_manifest.csv",
        "prepared": root / "prepared",
        "report": root / "dataset_audit_report.json",
    }


def write_report(
    path: Path,
    status: str,
    samples: Sequence[Sample],
    issues: Sequence[ValidationIssue],
    details: Mapping[str, object],
) -> None:
    counts = Counter(sample.sample_kind for sample in samples)
    payload = {
        "program": PROGRAM,
        "status": status,
        "generated_at_utc": datetime.now(timezone.utc).isoformat(),
        "class_names": {str(CLASS_ID): CLASS_NAME},
        "inventory": {
            "total": len(samples),
            "tray": counts["tray"],
            "negative": counts["negative"],
        },
        "issues": [asdict(issue) for issue in issues],
        "details": details,
    }
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def write_annotation_readme(annotation_dir: Path) -> None:
    text = f"""# G2 tray YOLO detection annotation workspace

- Task: axis-aligned object detection (not OBB, not segmentation)
- Class count: 1
- Class: `{CLASS_ID} = {CLASS_NAME}`
- Positive image: draw exactly one tight box around the complete visible tray.
- Negative image: keep the matching label file empty.
- Do not include robot arms, hands, table edges, cables, or people in the box.
- If the tray is materially cut off or ambiguous, move the sample out for review rather than guessing.

YOLO label format:

```text
class_id x_center y_center width height
```

All four geometry values are normalized to `[0, 1]`.

After annotation:

```bash
/usr/bin/python3.10 201_g2_tray_dataset_prepare_v1.py validate
/usr/bin/python3.10 201_g2_tray_dataset_prepare_v1.py split
```
"""
    (annotation_dir / "ANNOTATION_GUIDE.md").write_text(text, encoding="utf-8")


def add_shared_arguments(parser: argparse.ArgumentParser, default_root: Path) -> None:
    parser.add_argument("--project-root", type=Path, default=default_root)
    parser.add_argument(
        "--dataset-root",
        type=Path,
        help="Defaults to <project-root>/datasets/tray_yolo_v1.",
    )
    parser.add_argument(
        "--strict-manifest",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="Fail if raw image files and capture_manifest.csv do not match exactly.",
    )
    parser.add_argument("--log-level", choices=("DEBUG", "INFO", "WARNING", "ERROR"), default="INFO")


def build_parser(default_project_root: Path) -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Stage, validate, and split the one-class G2 tray YOLO detection dataset."
    )
    subparsers = parser.add_subparsers(dest="command", required=True)

    stage = subparsers.add_parser("stage", help="Create the annotation workspace from immutable raw images.")
    add_shared_arguments(stage, default_project_root)
    stage.add_argument("--transfer", choices=("copy", "hardlink", "symlink"), default="copy")
    stage.add_argument("--force", action="store_true")

    validate = subparsers.add_parser("validate", help="Validate all tray and negative labels.")
    add_shared_arguments(validate, default_project_root)

    split = subparsers.add_parser("split", help="Validate then build grouped train/validation sets.")
    add_shared_arguments(split, default_project_root)
    split.add_argument("--val-ratio", type=float, default=DEFAULT_VAL_RATIO)
    split.add_argument("--seed", type=int, default=DEFAULT_SEED)
    split.add_argument("--group-gap-s", type=float, default=DEFAULT_GROUP_GAP_S)
    split.add_argument("--transfer", choices=("copy", "hardlink", "symlink"), default="copy")
    split.add_argument("--force", action="store_true")
    return parser


def normalize_args(args: argparse.Namespace) -> None:
    args.project_root = args.project_root.expanduser().resolve()
    if args.dataset_root is None:
        args.dataset_root = args.project_root / "datasets" / "tray_yolo_v1"
    else:
        args.dataset_root = args.dataset_root.expanduser().resolve()
    if hasattr(args, "val_ratio") and not 0.05 <= args.val_ratio <= 0.50:
        raise ValueError("--val-ratio must be between 0.05 and 0.50")
    if hasattr(args, "group_gap_s") and args.group_gap_s < 0:
        raise ValueError("--group-gap-s cannot be negative")


def main(argv: Optional[Iterable[str]] = None) -> int:
    script = Path(__file__).resolve()
    default_root = discover_project_root(script)
    parser = build_parser(default_root)
    args = parser.parse_args(list(argv) if argv is not None else None)
    logging.basicConfig(
        level=getattr(logging, args.log_level),
        format="%(asctime)s %(levelname)s %(name)s: %(message)s",
        stream=sys.stderr,
    )
    normalize_args(args)
    LOGGER.info("Program=%s", PROGRAM)
    LOGGER.info("Safety boundary=OFFLINE_FILESYSTEM_ONLY; NO GDK; NO MOTION")
    LOGGER.info("Dataset root=%s", args.dataset_root)

    if args.command == "stage":
        return stage_dataset(args)
    if args.command == "validate":
        summary = validate_dataset(args)
        return 0 if summary.ok else 2
    if args.command == "split":
        return split_dataset(args)
    parser.error(f"Unknown command: {args.command}")
    return 2


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(130)
    except Exception as exc:
        LOGGER.exception("Dataset preparation failed: %s", exc)
        raise SystemExit(1)
