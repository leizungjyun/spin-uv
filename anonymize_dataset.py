"""
anonymize_dataset.py — 用 EgoBlur 给 dataset_ann/ 做人脸 + 车牌脱敏

依赖 (需在 conda env `egoblur` 里):
  torch / torchvision / opencv-python / numpy / tqdm

用法:
  conda run -n egoblur python anonymize_dataset.py \
      --src   C:/Users/zirui/Desktop/dataset_ann \
      --dst   C:/Users/zirui/Desktop/dataset_ann_blurred \
      --egoblur-root C:/Users/zirui/Desktop/2026大创/非结构化道路/workspace/CUVscapes/external/EgoBlur \
      --scale-factor 1.1

      可选: --only-split train     仅处理 train/ (调试用)
            --limit 5              仅处理前 N 张 (烟测)
"""

import argparse
import logging
import sys
from pathlib import Path


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--src", required=True, type=Path,
                    help="dataset_ann 路径 (含 train/val/test 子目录)")
    ap.add_argument("--dst", required=True, type=Path,
                    help="输出根目录 (会创建 train/val/test)")
    ap.add_argument("--egoblur-root", required=True, type=Path,
                    help="EgoBlur 仓库根 (含 gen2/script/) — 仅用于 import")
    ap.add_argument("--models-dir", type=Path, default=None,
                    help="模型目录 (含 ego_blur_*_gen2.jit). 默认 = egoblur-root/models. "
                         "注意 PyTorch C++ fopen 不支持非 ASCII 路径, 中文路径需用此参数指定 ASCII 备份位置.")
    ap.add_argument("--scale-factor", type=float, default=1.1,
                    help="检测框放大系数 (>1 即多 blur 一圈, 默认 1.1)")
    ap.add_argument("--only-split", choices=["train", "val", "test"],
                    help="仅处理指定 split (默认全部)")
    ap.add_argument("--limit", type=int,
                    help="仅处理每 split 前 N 张 (烟测用)")
    args = ap.parse_args()

    # 加路径再 import
    sys.path.insert(0, str(args.egoblur_root))

    from gen2.script.predictor import EgoblurDetector, ClassID
    from gen2.script.demo_ego_blur_gen2 import (
        visualize_image, get_device, _get_threshold,
    )
    from gen2.script.constants import (
        FACE_THRESHOLDS_GEN2, LP_THRESHOLDS_GEN2,
        RESIZE_MIN_GEN2, RESIZE_MAX_GEN2,
    )
    from tqdm import tqdm

    # 关掉 EgoBlur 所有逐图 INFO 日志, 只保留 tqdm 进度条
    logging.basicConfig(level=logging.WARNING)
    for logger_name in (
        "gen2.script.demo_ego_blur_gen2",
        "gen2.script.utils",
        "gen2.script.predictor",
    ):
        logging.getLogger(logger_name).setLevel(logging.WARNING)

    models_dir = args.models_dir if args.models_dir else (args.egoblur_root / "models")
    face_model = models_dir / "ego_blur_face_gen2.jit"
    lp_model = models_dir / "ego_blur_lp_gen2.jit"
    if not face_model.exists() or not lp_model.exists():
        sys.exit(f"ERROR: 模型缺失. 检查 {models_dir}")

    device = get_device()
    print(f"[init] device = {device}")

    print("[init] loading face detector ...")
    face_thr = _get_threshold(None, None, FACE_THRESHOLDS_GEN2)
    face_det = EgoblurDetector(
        model_path=str(face_model),
        device=device,
        detection_class=ClassID.FACE,
        score_threshold=face_thr,
        nms_iou_threshold=0.3,
        resize_aug={"min_size_test": RESIZE_MIN_GEN2, "max_size_test": RESIZE_MAX_GEN2},
    )

    print("[init] loading license-plate detector ...")
    lp_thr = _get_threshold(None, None, LP_THRESHOLDS_GEN2)
    lp_det = EgoblurDetector(
        model_path=str(lp_model),
        device=device,
        detection_class=ClassID.LICENSE_PLATE,
        score_threshold=lp_thr,
        nms_iou_threshold=0.3,
        resize_aug={"min_size_test": RESIZE_MIN_GEN2, "max_size_test": RESIZE_MAX_GEN2},
    )

    splits = [args.only_split] if args.only_split else ["train", "val", "test"]
    grand_total = 0
    grand_failed = 0

    for split in splits:
        src_dir = args.src / split
        if not src_dir.exists():
            print(f"[skip] {src_dir} 不存在")
            continue
        dst_dir = args.dst / split
        dst_dir.mkdir(parents=True, exist_ok=True)
        images = sorted(src_dir.glob("*.png"))
        if args.limit:
            images = images[: args.limit]
        print(f"\n[{split}] {len(images)} images → {dst_dir}")
        for img_path in tqdm(images, desc=split, unit="img"):
            out_path = dst_dir / img_path.name
            try:
                visualize_image(
                    input_image_path=str(img_path),
                    face_detector=face_det,
                    lp_detector=lp_det,
                    output_image_path=str(out_path),
                    scale_factor_detections=args.scale_factor,
                )
                grand_total += 1
            except Exception as e:
                print(f"  FAIL {img_path.name}: {e}")
                grand_failed += 1

    print(f"\n=== 完成 ===  ok={grand_total}  failed={grand_failed}  out={args.dst}")


if __name__ == "__main__":
    main()
