"""
organize_for_annotation.py — CUVscapes 标注前数据整理 (single-tier + sequence-level split)

设计原则:
  1. Sequence-level 80/10/10 split (deterministic, seed=42).
     一条 sequence 整体进入一个 split, 防止近邻帧 train↔val/test 泄漏.
  2. 单一 fine 标注层 (no fine/coarse). 现代数据集主流做法 (ACDC/MUSES/WildScenes).
  3. 单一采样 stride (--every-n-frames 30). 每个 sequence 第 W=20 帧起每 30 帧抽 1 张.
  4. 输出 dataset_ann/{train,val,test}/ 三个子文件夹, 直接对应 Roboflow 三个 batch / 三个 project.

用法:
  python organize_for_annotation.py \
      --dataset-root  C:/Users/zirui/Desktop/dataset_sequences \
      --output-root   C:/Users/zirui/Desktop/dataset_ann \
      --every-n-frames 30 \
      --skip-first-n-frames 20 \
      --train-ratio 0.8 --val-ratio 0.1 \
      --seed 42

仅依赖标准库.
"""

import argparse
import csv
import hashlib
import json
import shutil
import sys
from pathlib import Path


def assign_splits(seq_names, train_ratio, val_ratio, seed):
    """Sequence-level 𝐝𝐞𝐭𝐞𝐫𝐦𝐢𝐧𝐢𝐬𝐭𝐢𝐜 𝐡𝐚𝐬𝐡-𝐛𝐚𝐬𝐞𝐝 split.

    每个 sequence 的 split 仅依赖于其自己的名字 + seed + ratios,
    与其他 sequence 在不在列表中无关. 这保证: 加新 sequence 时,
    旧 sequence 的 split 𝐧𝐞𝐯𝐞𝐫 𝐜𝐡𝐚𝐧𝐠𝐞𝐬.

    返回 dict[seq_name] -> 'train'|'val'|'test'.
    """
    assignment = {}
    for name in seq_names:
        h = hashlib.sha256(f"{seed}:{name}".encode("utf-8")).digest()
        # 取前 8 字节作 [0,1) 均匀采样
        u = int.from_bytes(h[:8], "big") / (1 << 64)
        if u < train_ratio:
            assignment[name] = "train"
        elif u < train_ratio + val_ratio:
            assignment[name] = "val"
        else:
            assignment[name] = "test"
    return assignment


def sample_sequence(idx_csv, every_n, skip_first_n):
    """单 sequence 按帧 stride 采样. 返回 (sampled_rows, raw_total, used_total)."""
    with idx_csv.open(encoding="utf-8") as f:
        all_rows = list(csv.DictReader(f))
    all_rows.sort(key=lambda r: int(r["frame_id"]))
    raw_total = len(all_rows)
    rows = [r for r in all_rows if int(r["frame_id"]) >= skip_first_n]
    sampled = []
    last_i = -every_n
    for i, r in enumerate(rows):
        if i - last_i >= every_n:
            sampled.append(r)
            last_i = i
    return sampled, raw_total, len(rows)


def short_seq_name(seq_dir_name):
    return seq_dir_name.replace("sequence_", "seq", 1)


def main():
    ap = argparse.ArgumentParser(description="CUVscapes annotation pre-organizer (single-tier + split)")
    ap.add_argument("--dataset-root", required=True, type=Path)
    ap.add_argument("--output-root", required=True, type=Path)
    ap.add_argument("--every-n-frames", type=int, default=30,
                    help="采样 stride: 每 N 帧抽 1 张 (默认 30)")
    ap.add_argument("--skip-first-n-frames", type=int, default=20,
                    help="丢弃 frame_id < N 的帧 (相机曝光稳态前, 默认 20)")
    ap.add_argument("--train-ratio", type=float, default=0.8)
    ap.add_argument("--val-ratio", type=float, default=0.1)
    ap.add_argument("--seed", type=int, default=42,
                    help="sequence 级 split 随机种子, 默认 42")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--overwrite", action="store_true",
                    help="先删除 output-root 下的 train/, val/, test/ (避免 orphan 文件)")
    args = ap.parse_args()

    if not args.dataset_root.exists():
        sys.exit(f"ERROR: dataset-root does not exist: {args.dataset_root}")

    # 扫 sequences
    seq_dirs = sorted(p for p in args.dataset_root.iterdir()
                      if p.is_dir() and p.name.startswith("sequence_"))
    if not seq_dirs:
        sys.exit(f"ERROR: no sequence_* dirs under {args.dataset_root}")

    # Sequence-level split
    splits = assign_splits([s.name for s in seq_dirs],
                           args.train_ratio, args.val_ratio, args.seed)

    # 准备目录 (--overwrite 先清空, 避免旧分配残留)
    if not args.dry_run:
        if args.overwrite:
            for split in ("train", "val", "test"):
                d = args.output_root / split
                if d.exists():
                    shutil.rmtree(d)
        for split in ("train", "val", "test"):
            (args.output_root / split).mkdir(parents=True, exist_ok=True)
        (args.output_root / "manifests").mkdir(parents=True, exist_ok=True)

    manifest = []
    missing_src = []
    per_seq_stats = []

    for seq_dir in seq_dirs:
        idx_csv = seq_dir / "frames" / "frame_index.csv"
        if not idx_csv.exists():
            print(f"  SKIP {seq_dir.name}: missing frame_index.csv")
            continue
        split = splits[seq_dir.name]
        sampled, raw_total, used_total = sample_sequence(
            idx_csv, args.every_n_frames, args.skip_first_n_frames)

        n_kept = 0
        dst_dir = args.output_root / split
        for r in sampled:
            src = seq_dir / r["rgb_path"]
            if not src.exists():
                missing_src.append((seq_dir.name, r["frame_id"], r["rgb_path"]))
                continue
            new_name = f"{short_seq_name(seq_dir.name)}_f{int(r['frame_id']):06d}.png"
            dst = dst_dir / new_name
            if not args.dry_run:
                shutil.copy2(src, dst)
            manifest.append({
                "new_name": new_name,
                "sequence": seq_dir.name,
                "frame_id": r["frame_id"],
                "relative_time_s": r["relative_time_s"],
                "split": split,
                "original_rgb": str(src),
            })
            n_kept += 1

        per_seq_stats.append((seq_dir.name, split, raw_total, used_total, n_kept))

    # Write manifests
    if not args.dry_run:
        manifest_path = args.output_root / "manifests" / "sampling_manifest.csv"
        with manifest_path.open("w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=[
                "new_name", "sequence", "frame_id", "relative_time_s",
                "split", "original_rgb",
            ])
            w.writeheader()
            w.writerows(manifest)

        # split assignment 也单独存一份, 方便审查
        split_json = args.output_root / "manifests" / "split_assignment.json"
        with split_json.open("w", encoding="utf-8") as f:
            json.dump({
                "seed": args.seed,
                "train_ratio": args.train_ratio,
                "val_ratio": args.val_ratio,
                "test_ratio": 1.0 - args.train_ratio - args.val_ratio,
                "every_n_frames": args.every_n_frames,
                "skip_first_n_frames": args.skip_first_n_frames,
                "assignment": splits,
            }, f, indent=2)

        if missing_src:
            miss_log = args.output_root / "manifests" / "missing_source_files.csv"
            with miss_log.open("w", newline="", encoding="utf-8") as f:
                w = csv.writer(f)
                w.writerow(["sequence", "frame_id", "rgb_path_in_csv"])
                w.writerows(missing_src)

    # Report
    print(f"\n=== Per-Sequence Sampling (seed={args.seed}) ===")
    print(f"{'sequence':<32} {'split':<6} {'raw':>5} {'used':>5} {'kept':>5}")
    for name, split, raw, used, kept in per_seq_stats:
        print(f"{name:<32} {split:<6} {raw:>5} {used:>5} {kept:>5}")

    print(f"\n=== Per-Split Totals ===")
    for split in ("train", "val", "test"):
        n_seqs = sum(1 for s in per_seq_stats if s[1] == split)
        n_kept = sum(s[4] for s in per_seq_stats if s[1] == split)
        print(f"  {split:<5}: {n_seqs:>2} seqs  →  {n_kept:>4} images")

    n_total = sum(s[4] for s in per_seq_stats)
    print(f"\n=== Grand Total ===")
    print(f"  raw frames           : {sum(s[2] for s in per_seq_stats)}")
    print(f"  after warm-up (skip {args.skip_first_n_frames}): {sum(s[3] for s in per_seq_stats)}")
    print(f"  missing on disk       : {len(missing_src)}")
    print(f"  TOTAL annotated images: {n_total}")
    if args.dry_run:
        print("  (DRY RUN — no files copied)")
    else:
        print(f"  output                : {args.output_root}/{{train,val,test}}/")
        print(f"  manifest              : {args.output_root}/manifests/sampling_manifest.csv")
        print(f"  split assignment      : {args.output_root}/manifests/split_assignment.json")


if __name__ == "__main__":
    main()
