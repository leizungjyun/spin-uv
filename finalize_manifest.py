"""
finalize_manifest.py — 人工筛选后, 同步 manifest

工作流:
  1. organize_for_annotation.py 跑完 → dataset_ann/{train,val,test}/ + manifests/sampling_manifest.csv
  2. Leader 在 train/val/test 文件夹里手动删除不要的 PNG
  3. 跑这个脚本 → 生成 manifests/sampling_manifest_final.csv (只含留下的图)

输出:
  - manifests/sampling_manifest_final.csv  (筛选后的真源)
  - manifests/curation_report.txt          (筛掉了什么, 用于论文 method 节)

用法:
  python finalize_manifest.py --output-root C:/Users/zirui/Desktop/dataset_ann
"""

import argparse
import csv
import sys
from collections import Counter
from pathlib import Path


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--output-root", required=True, type=Path,
                    help="dataset_ann 目录 (含 train/, val/, test/, manifests/)")
    args = ap.parse_args()

    initial_csv = args.output_root / "manifests" / "sampling_manifest.csv"
    if not initial_csv.exists():
        sys.exit(f"ERROR: {initial_csv} not found. Run organize_for_annotation.py first.")

    # 扫现存文件 (同时记录每个文件所在的 split 子目录)
    surviving = {}  # filename -> split (from on-disk location)
    for split in ("train", "val", "test"):
        d = args.output_root / split
        if not d.exists():
            continue
        for p in d.iterdir():
            if p.suffix.lower() == ".png":
                surviving[p.name] = split

    # 读初始 manifest, 过滤
    with initial_csv.open(encoding="utf-8") as f:
        rows = list(csv.DictReader(f))

    kept, removed, mismatched = [], [], []
    for r in rows:
        if r["new_name"] not in surviving:
            removed.append(r)
        elif surviving[r["new_name"]] != r["split"]:
            # 文件还在, 但被人工挪到了别的 split 子目录 — 异常, 记录但仍保留
            mismatched.append((r["new_name"], r["split"], surviving[r["new_name"]]))
            r["split"] = surviving[r["new_name"]]  # 以磁盘为准
            kept.append(r)
        else:
            kept.append(r)

    # 写 final manifest
    final_csv = args.output_root / "manifests" / "sampling_manifest_final.csv"
    with final_csv.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=rows[0].keys() if rows else [])
        w.writeheader()
        w.writerows(kept)

    # 报告
    initial_split = Counter(r["split"] for r in rows)
    kept_split = Counter(r["split"] for r in kept)
    removed_split = Counter(r["split"] for r in removed)
    removed_by_seq = Counter(r["sequence"] for r in removed)

    report_path = args.output_root / "manifests" / "curation_report.txt"
    with report_path.open("w", encoding="utf-8") as f:
        f.write("CUVscapes Manual Curation Report\n")
        f.write("=================================\n\n")
        f.write("Initial:\n")
        for sp in ("train", "val", "test"):
            f.write(f"  {sp:<6}: {initial_split.get(sp, 0)}\n")
        f.write(f"  TOTAL : {len(rows)}\n\n")
        f.write("Kept:\n")
        for sp in ("train", "val", "test"):
            f.write(f"  {sp:<6}: {kept_split.get(sp, 0)}\n")
        f.write(f"  TOTAL : {len(kept)}\n\n")
        f.write("Removed:\n")
        for sp in ("train", "val", "test"):
            f.write(f"  {sp:<6}: {removed_split.get(sp, 0)}\n")
        f.write(f"  TOTAL : {len(removed)}\n")
        f.write(f"  Rate  : {len(removed)/max(1,len(rows))*100:.1f}%\n\n")
        if mismatched:
            f.write(f"Mismatched (file moved across split folders, manifest synced to disk):\n")
            for name, was, now in mismatched:
                f.write(f"  {name}: {was} -> {now}\n")
            f.write("\n")
        f.write("Removed per sequence (top 10):\n")
        for seq, n in removed_by_seq.most_common(10):
            f.write(f"  {seq:<32} {n}\n")

    print(f"\n=== Curation Summary ===")
    for sp in ("train", "val", "test"):
        print(f"  {sp:<6}: initial {initial_split.get(sp,0):>4} → kept {kept_split.get(sp,0):>4}  "
              f"(removed {removed_split.get(sp,0)}, {removed_split.get(sp,0)/max(1,initial_split.get(sp,0))*100:.1f}%)")
    print(f"  TOTAL : initial {len(rows)} → kept {len(kept)}  "
          f"(removed {len(removed)}, {len(removed)/max(1,len(rows))*100:.1f}%)")
    if mismatched:
        print(f"  ⚠ {len(mismatched)} files moved across splits — manifest re-synced to disk location")
    print(f"\nFinal manifest:  {final_csv}")
    print(f"Curation report: {report_path}")


if __name__ == "__main__":
    main()
