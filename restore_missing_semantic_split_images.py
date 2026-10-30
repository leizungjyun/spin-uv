"""
Restore split-source images that were absent from the Roboflow COCO export.

This keeps the release split image counts aligned with the agreed 688/92/88
semantic subset. Restored images are added to the relevant split folder and to
the split COCO image table without synthetic annotations.
"""

from __future__ import annotations

import csv
import json
import shutil
from pathlib import Path


SEG_SPLIT_ROOT = Path("C:/Users/zirui/Desktop/dataset/dataset_seg_split")
MISSING_CSV = SEG_SPLIT_ROOT / "manifests" / "missing_from_roboflow_export.csv"
SPLITS = ("train", "val", "test")


def main() -> None:
    if not MISSING_CSV.exists():
        raise SystemExit(f"Missing report: {MISSING_CSV}")

    with MISSING_CSV.open(encoding="utf-8") as f:
        missing_rows = list(csv.DictReader(f))

    restored = []
    for row in missing_rows:
        split = row["split"]
        if split not in SPLITS:
            raise SystemExit(f"Unexpected split {split!r} in {MISSING_CSV}")

        src = Path(row["split_path"])
        if not src.exists():
            raise SystemExit(f"Missing split-source image: {src}")

        dst = SEG_SPLIT_ROOT / split / row["original_name"]
        if not dst.exists():
            shutil.copy2(src, dst)
        restored.append(row)

    for split in SPLITS:
        coco_path = SEG_SPLIT_ROOT / split / "_annotations.coco.json"
        with coco_path.open(encoding="utf-8") as f:
            coco = json.load(f)

        existing_names = {image["file_name"] for image in coco.get("images", [])}
        next_id = max((image["id"] for image in coco.get("images", [])), default=-1) + 1
        for row in restored:
            if row["split"] != split or row["original_name"] in existing_names:
                continue
            coco.setdefault("images", []).append(
                {
                    "id": next_id,
                    "license": 1,
                    "file_name": row["original_name"],
                    "height": 720,
                    "width": 1280,
                    "date_captured": "2026-05-07T00:00:00+08:00",
                    "extra": {"name": row["original_name"]},
                }
            )
            existing_names.add(row["original_name"])
            next_id += 1

        with coco_path.open("w", encoding="utf-8") as f:
            json.dump(coco, f, ensure_ascii=False)

    print(f"Restored {len(restored)} semantic split images into {SEG_SPLIT_ROOT}")


if __name__ == "__main__":
    main()
