"""
Generate Croissant JSON-LD metadata for the SPIN-UV Hugging Face release.

The generated file describes both release blocks:
  - dataset_sequences: raw multimodal sequences, excluding config snapshots.
  - dataset_seg_split: processed semantic segmentation split, excluding manifests.
"""

from __future__ import annotations

import csv
import json
from collections import Counter
from datetime import date
from pathlib import Path


DATASET_ROOT = Path("C:/Users/zirui/Desktop/dataset")
RAW_ROOT = DATASET_ROOT / "dataset_sequences"
SEG_ROOT = DATASET_ROOT / "dataset_seg_split"
OUTPUT = DATASET_ROOT / "croissant.json"
REPO_URL = "https://huggingface.co/datasets/ruikle123/SPIN-UV"
SPLITS = ("train", "val", "test")


def count_files(pattern: str) -> tuple[int, int]:
    files = list(DATASET_ROOT.glob(pattern))
    return len(files), sum(p.stat().st_size for p in files if p.is_file())


def bytes_for_files(files: list[Path]) -> int:
    return sum(p.stat().st_size for p in files if p.is_file())


def sequence_records() -> list[dict]:
    records = []
    for seq_dir in sorted(RAW_ROOT.glob("sequence_*")):
        frame_index = seq_dir / "frames" / "frame_index.csv"
        state_csv = seq_dir / "state" / "state.csv"
        frame_count = 0
        synced_count = 0
        state_count = 0
        if frame_index.exists():
            with frame_index.open(encoding="utf-8") as f:
                frame_count = sum(1 for _ in csv.DictReader(f))
        synced_csv = seq_dir / "frames" / "synced_frame_state.csv"
        if synced_csv.exists():
            with synced_csv.open(encoding="utf-8") as f:
                synced_count = sum(1 for _ in csv.DictReader(f))
        if state_csv.exists():
            with state_csv.open(encoding="utf-8") as f:
                state_count = sum(1 for _ in csv.DictReader(f))
        records.append(
            {
                "raw_sequences/sequence_id": seq_dir.name,
                "raw_sequences/frame_count": frame_count,
                "raw_sequences/synced_state_records": synced_count,
                "raw_sequences/high_rate_state_samples": state_count,
            }
        )
    return records


def coco_counts() -> dict[str, dict]:
    out = {}
    category_names: list[str] = []
    for split in SPLITS:
        coco_path = SEG_ROOT / split / "_annotations.coco.json"
        with coco_path.open(encoding="utf-8") as f:
            coco = json.load(f)
        png_count = len(list((SEG_ROOT / split).glob("*.png")))
        out[split] = {
            "images": len(coco.get("images", [])),
            "png_files": png_count,
            "annotations": len(coco.get("annotations", [])),
        }
        if not category_names:
            category_names = [
                cat["name"]
                for cat in coco.get("categories", [])
                if cat.get("name") != "CUVscapes"
            ]
    out["_categories"] = {"names": category_names}
    return out


def file_sets() -> list[dict]:
    return [
        {
            "@type": "cr:FileSet",
            "@id": "raw-sequence-files",
            "name": "Raw sequence files",
            "description": "Processed raw multimodal sequence folders, excluding per-sequence config snapshots.",
            "encodingFormat": "application/octet-stream",
            "includes": "dataset_sequences/**",
            "excludes": "dataset_sequences/**/meta/config_snapshot.json",
        },
        {
            "@type": "cr:FileSet",
            "@id": "raw-rgb-images",
            "name": "Raw RGB images",
            "encodingFormat": "image/png",
            "includes": "dataset_sequences/*/frames/rgb/*.png",
        },
        {
            "@type": "cr:FileSet",
            "@id": "raw-depth-images",
            "name": "Raw depth images",
            "encodingFormat": "image/png",
            "includes": "dataset_sequences/*/frames/depth/*.png",
        },
        {
            "@type": "cr:FileSet",
            "@id": "raw-frame-index-files",
            "name": "Frame index CSV files",
            "encodingFormat": "text/csv",
            "includes": "dataset_sequences/*/frames/frame_index.csv",
        },
        {
            "@type": "cr:FileSet",
            "@id": "raw-synced-frame-state-files",
            "name": "Frame-synchronized riding-state CSV files",
            "encodingFormat": "text/csv",
            "includes": "dataset_sequences/*/frames/synced_frame_state.csv",
        },
        {
            "@type": "cr:FileSet",
            "@id": "raw-high-rate-state-files",
            "name": "High-rate riding-state CSV files",
            "encodingFormat": "text/csv",
            "includes": "dataset_sequences/*/state/state.csv",
        },
        {
            "@type": "cr:FileSet",
            "@id": "raw-event-log-files",
            "name": "Event log CSV files",
            "encodingFormat": "text/csv",
            "includes": "dataset_sequences/*/events/events.csv",
        },
        {
            "@type": "cr:FileSet",
            "@id": "raw-session-metadata-files",
            "name": "Session metadata JSON files",
            "encodingFormat": "application/json",
            "includes": "dataset_sequences/*/meta/session.json",
        },
        {
            "@type": "cr:FileSet",
            "@id": "raw-camera-metadata-files",
            "name": "Camera metadata JSON files",
            "encodingFormat": "application/json",
            "includes": "dataset_sequences/*/meta/camera.json",
        },
        {
            "@type": "cr:FileSet",
            "@id": "semantic-train-images",
            "name": "Semantic train images",
            "encodingFormat": "image/png",
            "includes": "dataset_seg_split/train/*.png",
        },
        {
            "@type": "cr:FileSet",
            "@id": "semantic-val-images",
            "name": "Semantic validation images",
            "encodingFormat": "image/png",
            "includes": "dataset_seg_split/val/*.png",
        },
        {
            "@type": "cr:FileSet",
            "@id": "semantic-test-images",
            "name": "Semantic test images",
            "encodingFormat": "image/png",
            "includes": "dataset_seg_split/test/*.png",
        },
        {
            "@type": "cr:FileObject",
            "@id": "semantic-train-coco",
            "name": "COCO train annotations",
            "contentUrl": "dataset_seg_split/train/_annotations.coco.json",
            "encodingFormat": "application/json",
        },
        {
            "@type": "cr:FileObject",
            "@id": "semantic-val-coco",
            "name": "COCO validation annotations",
            "contentUrl": "dataset_seg_split/val/_annotations.coco.json",
            "encodingFormat": "application/json",
        },
        {
            "@type": "cr:FileObject",
            "@id": "semantic-test-coco",
            "name": "COCO test annotations",
            "contentUrl": "dataset_seg_split/test/_annotations.coco.json",
            "encodingFormat": "application/json",
        },
        {
            "@type": "cr:FileObject",
            "@id": "roboflow-readme",
            "name": "Roboflow export README",
            "contentUrl": "dataset_seg_split/README.roboflow.txt",
            "encodingFormat": "text/plain",
        },
    ]


def record_sets(seq_rows: list[dict], counts: dict[str, dict]) -> list[dict]:
    category_data = [
        {
            "semantic_categories/id": idx,
            "semantic_categories/name": name,
        }
        for idx, name in enumerate(counts["_categories"]["names"])
    ]
    split_data = [
        {
            "semantic_splits/split": split,
            "semantic_splits/image_count": counts[split]["images"],
            "semantic_splits/png_file_count": counts[split]["png_files"],
            "semantic_splits/coco_annotation_count": counts[split]["annotations"],
        }
        for split in SPLITS
    ]
    modality_specs = [
        ("raw_rgb_images", "dataset_sequences/*/frames/rgb/*.png", "image/png"),
        ("raw_depth_images", "dataset_sequences/*/frames/depth/*.png", "image/png"),
        ("frame_index_tables", "dataset_sequences/*/frames/frame_index.csv", "text/csv"),
        ("synced_frame_state_tables", "dataset_sequences/*/frames/synced_frame_state.csv", "text/csv"),
        ("high_rate_state_tables", "dataset_sequences/*/state/state.csv", "text/csv"),
        ("event_log_tables", "dataset_sequences/*/events/events.csv", "text/csv"),
        ("session_metadata", "dataset_sequences/*/meta/session.json", "application/json"),
        ("camera_metadata", "dataset_sequences/*/meta/camera.json", "application/json"),
    ]
    modality_data = []
    for name, pattern, media_type in modality_specs:
        n, size = count_files(pattern)
        modality_data.append(
            {
                "raw_modalities/name": name,
                "raw_modalities/path_pattern": pattern,
                "raw_modalities/media_type": media_type,
                "raw_modalities/file_count": n,
                "raw_modalities/total_bytes": size,
            }
        )

    return [
        {
            "@type": "cr:RecordSet",
            "@id": "raw_sequences",
            "name": "Raw sequence summary",
            "description": "One record per released traversal sequence.",
            "key": {"@id": "raw_sequences/sequence_id"},
            "field": [
                {"@type": "cr:Field", "@id": "raw_sequences/sequence_id", "dataType": "sc:Text"},
                {"@type": "cr:Field", "@id": "raw_sequences/frame_count", "dataType": "sc:Integer"},
                {"@type": "cr:Field", "@id": "raw_sequences/synced_state_records", "dataType": "sc:Integer"},
                {"@type": "cr:Field", "@id": "raw_sequences/high_rate_state_samples", "dataType": "sc:Integer"},
            ],
            "data": seq_rows,
        },
        {
            "@type": "cr:RecordSet",
            "@id": "raw_modalities",
            "name": "Raw modality file summary",
            "description": "Counts and path patterns for the released raw modalities.",
            "key": {"@id": "raw_modalities/name"},
            "field": [
                {"@type": "cr:Field", "@id": "raw_modalities/name", "dataType": "sc:Text"},
                {"@type": "cr:Field", "@id": "raw_modalities/path_pattern", "dataType": "sc:Text"},
                {"@type": "cr:Field", "@id": "raw_modalities/media_type", "dataType": "sc:Text"},
                {"@type": "cr:Field", "@id": "raw_modalities/file_count", "dataType": "sc:Integer"},
                {"@type": "cr:Field", "@id": "raw_modalities/total_bytes", "dataType": "sc:Integer"},
            ],
            "data": modality_data,
        },
        {
            "@type": "cr:RecordSet",
            "@id": "semantic_splits",
            "name": "Semantic segmentation split summary",
            "description": "Sequence-level train/validation/test split for the processed semantic segmentation subset.",
            "key": {"@id": "semantic_splits/split"},
            "field": [
                {"@type": "cr:Field", "@id": "semantic_splits/split", "dataType": "sc:Text"},
                {"@type": "cr:Field", "@id": "semantic_splits/image_count", "dataType": "sc:Integer"},
                {"@type": "cr:Field", "@id": "semantic_splits/png_file_count", "dataType": "sc:Integer"},
                {"@type": "cr:Field", "@id": "semantic_splits/coco_annotation_count", "dataType": "sc:Integer"},
            ],
            "data": split_data,
        },
        {
            "@type": "cr:RecordSet",
            "@id": "semantic_categories",
            "name": "Semantic segmentation categories",
            "description": "Native SPIN-UV semantic labels used by the COCO annotation files.",
            "key": {"@id": "semantic_categories/id"},
            "field": [
                {"@type": "cr:Field", "@id": "semantic_categories/id", "dataType": "sc:Integer"},
                {"@type": "cr:Field", "@id": "semantic_categories/name", "dataType": "sc:Text"},
            ],
            "data": category_data,
        },
        {
            "@type": "cr:RecordSet",
            "@id": "semantic_images",
            "name": "Semantic image files",
            "description": "Image content and filenames for the processed semantic subset.",
            "field": [
                {
                    "@type": "cr:Field",
                    "@id": "semantic_images/train_content",
                    "description": "Train image content.",
                    "dataType": "sc:ImageObject",
                    "source": {
                        "fileSet": {"@id": "semantic-train-images"},
                        "extract": {"fileProperty": "content"},
                    },
                },
                {
                    "@type": "cr:Field",
                    "@id": "semantic_images/val_content",
                    "description": "Validation image content.",
                    "dataType": "sc:ImageObject",
                    "source": {
                        "fileSet": {"@id": "semantic-val-images"},
                        "extract": {"fileProperty": "content"},
                    },
                },
                {
                    "@type": "cr:Field",
                    "@id": "semantic_images/test_content",
                    "description": "Test image content.",
                    "dataType": "sc:ImageObject",
                    "source": {
                        "fileSet": {"@id": "semantic-test-images"},
                        "extract": {"fileProperty": "content"},
                    },
                },
            ],
        },
    ]


def main() -> None:
    seq_rows = sequence_records()
    counts = coco_counts()
    raw_rgb_count, _ = count_files("dataset_sequences/*/frames/rgb/*.png")
    total_semantic_images = sum(counts[split]["images"] for split in SPLITS)
    all_raw_files = [
        p
        for p in RAW_ROOT.rglob("*")
        if p.is_file() and not (p.name == "config_snapshot.json" and p.parent.name == "meta")
    ]
    seg_files = [
        p
        for p in SEG_ROOT.rglob("*")
        if p.is_file() and "manifests" not in p.relative_to(SEG_ROOT).parts
    ]
    metadata = {
        "@context": {
            "@language": "en",
            "@vocab": "https://schema.org/",
            "sc": "https://schema.org/",
            "cr": "http://mlcommons.org/croissant/",
            "dct": "http://purl.org/dc/terms/",
            "citeAs": "cr:citeAs",
            "column": "cr:column",
            "conformsTo": "dct:conformsTo",
            "data": {"@id": "cr:data", "@type": "@json"},
            "dataType": {"@id": "cr:dataType", "@type": "@vocab"},
            "examples": {"@id": "cr:examples", "@type": "@json"},
            "excludes": "cr:excludes",
            "extract": "cr:extract",
            "field": "cr:field",
            "fileObject": "cr:fileObject",
            "fileProperty": "cr:fileProperty",
            "fileSet": "cr:fileSet",
            "includes": "cr:includes",
            "jsonPath": "cr:jsonPath",
            "key": "cr:key",
            "recordSet": "cr:recordSet",
            "source": "cr:source",
        },
        "@type": "sc:Dataset",
        "@id": REPO_URL,
        "name": "SPIN-UV",
        "alternateName": "Single-track Perception in Unstructured Urban Villages",
        "description": (
            "SPIN-UV is a multimodal dataset for unstructured scene understanding "
            "in urban villages. The release pairs processed raw RGB-D and riding-state "
            "sequence folders with an anonymized RGB semantic segmentation subset split "
            "at sequence level into train, validation, and test partitions."
        ),
        "url": REPO_URL,
        "sameAs": REPO_URL,
        "license": "https://www.apache.org/licenses/LICENSE-2.0",
        "version": "1.0.0",
        "datePublished": str(date.today()),
        "dateModified": str(date.today()),
        "conformsTo": "http://mlcommons.org/croissant/1.0",
        "isAccessibleForFree": True,
        "creator": [{"@type": "sc:Organization", "name": "SPIN-UV Authors"}],
        "publisher": {"@type": "sc:Person", "name": "ruikle123"},
        "keywords": [
            "semantic segmentation",
            "RGB-D",
            "infrared",
            "urban villages",
            "unstructured roads",
            "single-track vehicle",
            "riding state",
            "multimodal perception",
        ],
        "inLanguage": "en",
        "encodingFormat": "application/ld+json",
        "measurementTechnique": [
            "Intel RealSense D435i RGB-D capture",
            "frame-level software synchronization",
            "Roboflow COCO semantic segmentation export",
        ],
        "variableMeasured": [
            "RGB image",
            "depth image",
            "riding state",
            "semantic segmentation polygon annotation",
            "sequence-level split",
        ],
        "size": [
            f"{len(seq_rows)} raw traversal sequences",
            f"{raw_rgb_count} raw RGB image files",
            f"{total_semantic_images} processed semantic images",
            f"{sum(counts[split]['annotations'] for split in SPLITS)} COCO polygon annotations",
        ],
        "distribution": file_sets(),
        "recordSet": record_sets(seq_rows, counts),
        "additionalProperty": [
            {
                "@type": "sc:PropertyValue",
                "name": "Raw files excluded from upload",
                "value": "dataset_sequences/**/meta/config_snapshot.json",
            },
            {
                "@type": "sc:PropertyValue",
                "name": "Planned upload file count",
                "value": len(all_raw_files) + len(seg_files) + 1,
            },
            {
                "@type": "sc:PropertyValue",
                "name": "Planned upload bytes excluding helper manifests",
                "value": bytes_for_files(all_raw_files) + bytes_for_files(seg_files) + 0,
            },
        ],
    }
    with OUTPUT.open("w", encoding="utf-8") as f:
        json.dump(metadata, f, indent=2, ensure_ascii=False)
        f.write("\n")
    print(f"Wrote {OUTPUT}")
    print(
        json.dumps(
            {
                "raw_sequences": len(seq_rows),
                "semantic_images": {split: counts[split]["images"] for split in SPLITS},
                "semantic_annotations": {split: counts[split]["annotations"] for split in SPLITS},
                "manifest_path_referenced": "dataset_seg_split/manifests" in OUTPUT.read_text(encoding="utf-8"),
            },
            indent=2,
        )
    )


if __name__ == "__main__":
    main()
