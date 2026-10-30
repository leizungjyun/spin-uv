"""
Split a Roboflow COCO export using existing unannotated split folders.

The Roboflow export may place all images in train/. This script maps each
Roboflow image back to its original filename through image["extra"]["name"],
uses pre-existing train/val/test image folders as the split authority, and
writes one COCO file per split.
"""

from __future__ import annotations

import argparse
import csv
import json
import re
import shutil
from collections import Counter, defaultdict
from pathlib import Path


DEFAULT_SEG_ROOT = Path("C:/Users/zirui/Desktop/dataset/dataset_seg")
DEFAULT_OUTPUT_ROOT = Path("C:/Users/zirui/Desktop/dataset/dataset_seg_split")
DEFAULT_RAW_ROOT = Path("C:/Users/zirui/Desktop/dataset/dataset_sequences")
DEFAULT_SPLIT_ROOTS = [
    Path("C:/Users/zirui/Desktop/dataset/dataset_ann_blurred"),
    Path("C:/Users/zirui/Desktop/dataset/dataset_ann_blurred2"),
]
SPLITS = ("train", "val", "test")


def original_name(image: dict) -> str:
    extra_name = image.get("extra", {}).get("name")
    if extra_name:
        return extra_name
    file_name = image.get("file_name", "")
    match = re.match(r"^(?P<stem>.+)_png\.rf\.[^.]+\.png$", file_name)
    if match:
        return f"{match.group('stem')}.png"
    return file_name


def build_split_map(split_roots: list[Path]) -> tuple[dict[str, dict], list[dict]]:
    split_map: dict[str, dict] = {}
    conflicts: list[dict] = []
    for root in split_roots:
        for split in SPLITS:
            split_dir = root / split
            if not split_dir.exists():
                continue
            for image_path in sorted(split_dir.glob("*.png")):
                record = {
                    "original_name": image_path.name,
                    "split": split,
                    "split_root": root.name,
                    "split_path": str(image_path),
                }
                previous = split_map.get(image_path.name)
                if previous is not None:
                    conflicts.append(
                        {
                            "original_name": image_path.name,
                            "first_split": previous["split"],
                            "first_root": previous["split_root"],
                            "second_split": split,
                            "second_root": root.name,
                        }
                    )
                else:
                    split_map[image_path.name] = record
    return split_map, conflicts


def write_csv(path: Path, rows: list[dict], fieldnames: list[str]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)


def raw_rgb_for_original(raw_root: Path, original: str) -> tuple[str, bool]:
    match = re.match(r"^seq(?P<seq>\d{8}_\d{6})_f(?P<frame>\d{6})\.png$", original)
    if not match:
        return "", False

    seq_dir = raw_root / f"sequence_{match.group('seq')}"
    frame_index = seq_dir / "frames" / "frame_index.csv"
    if not frame_index.exists():
        return "", False

    frame_id = int(match.group("frame"))
    with frame_index.open(encoding="utf-8") as f:
        for row in csv.DictReader(f):
            if int(row["frame_id"]) == frame_id:
                raw_path = seq_dir / row["rgb_path"]
                return str(raw_path), raw_path.exists()
    return "", False


def clean_output_root(output_root: Path) -> None:
    output_root.mkdir(parents=True, exist_ok=True)
    for split in SPLITS:
        split_dir = output_root / split
        if split_dir.exists():
            shutil.rmtree(split_dir)
        split_dir.mkdir(parents=True, exist_ok=True)
    manifests_dir = output_root / "manifests"
    if manifests_dir.exists():
        shutil.rmtree(manifests_dir)
    manifests_dir.mkdir(parents=True, exist_ok=True)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--seg-root", type=Path, default=DEFAULT_SEG_ROOT)
    parser.add_argument("--output-root", type=Path, default=DEFAULT_OUTPUT_ROOT)
    parser.add_argument("--raw-root", type=Path, default=DEFAULT_RAW_ROOT)
    parser.add_argument("--split-root", action="append", type=Path, dest="split_roots")
    parser.add_argument("--overwrite", action="store_true")
    args = parser.parse_args()

    split_roots = args.split_roots or DEFAULT_SPLIT_ROOTS
    roboflow_train_dir = args.seg_root / "train"
    coco_path = roboflow_train_dir / "_annotations.coco.json"
    if not coco_path.exists():
        raise SystemExit(f"Missing COCO file: {coco_path}")

    split_map, conflicts = build_split_map(split_roots)
    if conflicts:
        write_csv(
            args.output_root / "manifests" / "split_conflicts.csv",
            conflicts,
            ["original_name", "first_split", "first_root", "second_split", "second_root"],
        )
        raise SystemExit(f"Found {len(conflicts)} duplicate/conflicting split-source files.")

    if args.output_root.exists() and not args.overwrite:
        raise SystemExit(f"Output root exists; pass --overwrite to replace it: {args.output_root}")
    clean_output_root(args.output_root)

    with coco_path.open(encoding="utf-8") as f:
        coco = json.load(f)

    images = coco.get("images", [])
    annotations = coco.get("annotations", [])
    image_by_id = {image["id"]: image for image in images}
    image_split: dict[int, str] = {}
    matched_rows: list[dict] = []
    extra_in_coco: list[dict] = []

    for image in images:
        orig = original_name(image)
        split_record = split_map.get(orig)
        if split_record is None:
            extra_in_coco.append(
                {
                    "original_name": orig,
                    "roboflow_file": image.get("file_name", ""),
                    "image_id": image.get("id", ""),
                }
            )
            continue

        src = roboflow_train_dir / image["file_name"]
        if not src.exists():
            raise SystemExit(f"COCO image missing on disk: {src}")

        split = split_record["split"]
        image_split[image["id"]] = split
        shutil.copy2(src, args.output_root / split / image["file_name"])
        matched_rows.append(
            {
                "split": split,
                "original_name": orig,
                "roboflow_file": image["file_name"],
                "image_id": image["id"],
                "split_root": split_record["split_root"],
                "split_path": split_record["split_path"],
            }
        )

    coco_originals = {original_name(image) for image in images}
    missing_from_coco = []
    for original, record in sorted(split_map.items()):
        if original in coco_originals:
            continue
        raw_rgb_path, raw_rgb_exists = raw_rgb_for_original(args.raw_root, original)
        roboflow_hits = sorted(p.name for p in roboflow_train_dir.glob(original.replace(".png", "*")))
        split_path = Path(record["split_path"])
        missing_from_coco.append(
            {
                "split": record["split"],
                "original_name": original,
                "split_root": record["split_root"],
                "split_path": record["split_path"],
                "split_file_exists": str(split_path.exists()).lower(),
                "split_file_size": split_path.stat().st_size if split_path.exists() else "",
                "raw_rgb_path": raw_rgb_path,
                "raw_rgb_exists": str(raw_rgb_exists).lower(),
                "roboflow_export_hits": ";".join(roboflow_hits),
            }
        )

    annotations_by_split: dict[str, list[dict]] = defaultdict(list)
    for ann in annotations:
        split = image_split.get(ann.get("image_id"))
        if split is not None:
            annotations_by_split[split].append(ann)

    images_by_split: dict[str, list[dict]] = defaultdict(list)
    for image in images:
        split = image_split.get(image["id"])
        if split is not None:
            images_by_split[split].append(image)

    for split in SPLITS:
        split_coco = {
            key: value
            for key, value in coco.items()
            if key not in {"images", "annotations"}
        }
        split_coco["images"] = images_by_split[split]
        split_coco["annotations"] = annotations_by_split[split]
        with (args.output_root / split / "_annotations.coco.json").open("w", encoding="utf-8") as f:
            json.dump(split_coco, f, ensure_ascii=False)

    readme_src = args.seg_root / "README.roboflow.txt"
    if readme_src.exists():
        shutil.copy2(readme_src, args.output_root / "README.roboflow.txt")

    write_csv(
        args.output_root / "manifests" / "split_match_report.csv",
        matched_rows,
        ["split", "original_name", "roboflow_file", "image_id", "split_root", "split_path"],
    )
    write_csv(
        args.output_root / "manifests" / "missing_from_roboflow_export.csv",
        missing_from_coco,
        [
            "split",
            "original_name",
            "split_root",
            "split_path",
            "split_file_exists",
            "split_file_size",
            "raw_rgb_path",
            "raw_rgb_exists",
            "roboflow_export_hits",
        ],
    )
    write_csv(
        args.output_root / "manifests" / "extra_in_roboflow_export.csv",
        extra_in_coco,
        ["original_name", "roboflow_file", "image_id"],
    )

    summary = {
        "split_source_total": len(split_map),
        "split_source_counts": Counter(record["split"] for record in split_map.values()),
        "roboflow_coco_images": len(images),
        "roboflow_coco_annotations": len(annotations),
        "matched_images": len(matched_rows),
        "matched_counts": Counter(row["split"] for row in matched_rows),
        "missing_from_roboflow_export": len(missing_from_coco),
        "missing_counts": Counter(row["split"] for row in missing_from_coco),
        "extra_in_roboflow_export": len(extra_in_coco),
        "annotation_counts": {split: len(annotations_by_split[split]) for split in SPLITS},
    }
    with (args.output_root / "manifests" / "split_summary.json").open("w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2, ensure_ascii=False)

    print(json.dumps(summary, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
