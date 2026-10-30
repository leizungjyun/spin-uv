"""
manual_blur_tool.py — 手动补刀: 给 EgoBlur 漏检的人脸/车牌打码, 视觉效果与 EgoBlur 一致

核心: 复用 EgoBlur visualize() 完全相同的 cv2.blur + 椭圆 mask 合成逻辑.
与 dataset_ann_blurred/ 里 EgoBlur 自动处理的图视觉风格 100% 一致.

用法:
  # 单张图 (改完直接覆盖)
  python manual_blur_tool.py --image path/to/img.png

  # 整个文件夹遍历 (按 ←→ 切图, S 保存覆盖, N 下一张, Q 退出)
  python manual_blur_tool.py --dir C:/Users/zirui/Desktop/dataset_ann_blurred/train

  # 不覆盖, 输出到另一目录
  python manual_blur_tool.py --dir <src> --out-dir <dst>

GUI 操作:
  ▎ 鼠标左键 拖拽   绘制 bbox
  ▎ B           对当前 bbox 应用 blur (matches EgoBlur exactly)
  ▎ U           撤销最后一次 blur
  ▎ R           重置到原图
  ▎ S           保存 (覆盖 或 写到 --out-dir)
  ▎ N           跳过不保存, 进入下一张 (--dir 模式)
  ▎ Q / Esc     退出

仅依赖: opencv-python, numpy (egoblur env 已装).
"""

import argparse
import sys
from pathlib import Path

import cv2
import numpy as np


# ──────────── 与 EgoBlur visualize() 完全等价的 blur ────────────
def egoblur_style_blur(image: np.ndarray, x1: int, y1: int, x2: int, y2: int) -> np.ndarray:
    """对 image[y1:y2, x1:x2] 应用 EgoBlur 默认风格的 blur. 返回新 image (不改原图)."""
    img_h, img_w = image.shape[:2]
    x1 = max(0, min(x1, img_w - 1))
    y1 = max(0, min(y1, img_h - 1))
    x2 = max(0, min(x2, img_w))
    y2 = max(0, min(y2, img_h))
    w, h = x2 - x1, y2 - y1
    if w <= 0 or h <= 0:
        return image.copy()

    image_fg = image.copy()
    mask = np.zeros((img_h, img_w, 1), dtype=np.uint8)

    # EgoBlur 原版默认参数
    ksize = (image.shape[0] // 2, image.shape[1] // 2)
    image_fg[y1:y2, x1:x2] = cv2.blur(image_fg[y1:y2, x1:x2], ksize)
    cv2.ellipse(mask, (((x1 + x2) // 2, (y1 + y2) // 2), (w, h), 0), 255, -1)

    inverse_mask = cv2.bitwise_not(mask)
    image_bg = cv2.bitwise_and(image, image, mask=inverse_mask)
    image_fg = cv2.bitwise_and(image_fg, image_fg, mask=mask)
    return cv2.add(image_bg, image_fg)


# ──────────── 编辑器状态 ────────────
class Editor:
    def __init__(self, src_path: Path, dst_path: Path):
        self.src_path = src_path
        self.dst_path = dst_path
        self.original = cv2.imread(str(src_path))
        if self.original is None:
            raise FileNotFoundError(src_path)
        self.history = [self.original.copy()]  # undo stack
        self.dragging = False
        self.start = None
        self.current_box = None  # (x1,y1,x2,y2) in original coords
        self.window_name = f"manual_blur_tool — {src_path.name} (B=blur, U=undo, R=reset, S=save, N=next, Q=quit)"
        self.action = None  # 'next' | 'quit' after main loop

    def view(self) -> np.ndarray:
        """当前要显示的图 (含正在绘制的 bbox 红框)."""
        img = self.history[-1].copy()
        if self.current_box is not None:
            x1, y1, x2, y2 = self.current_box
            cv2.rectangle(img, (x1, y1), (x2, y2), (0, 0, 255), 2)
        return img

    def on_mouse(self, event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN:
            self.dragging = True
            self.start = (x, y)
            self.current_box = (x, y, x, y)
        elif event == cv2.EVENT_MOUSEMOVE and self.dragging:
            x1, y1 = self.start
            self.current_box = (min(x1, x), min(y1, y), max(x1, x), max(y1, y))
        elif event == cv2.EVENT_LBUTTONUP:
            self.dragging = False
            x1, y1 = self.start
            self.current_box = (min(x1, x), min(y1, y), max(x1, x), max(y1, y))

    def apply_blur(self):
        if self.current_box is None:
            return
        x1, y1, x2, y2 = self.current_box
        if (x2 - x1) < 3 or (y2 - y1) < 3:
            return  # too small, skip
        new = egoblur_style_blur(self.history[-1], x1, y1, x2, y2)
        self.history.append(new)
        self.current_box = None
        print(f"  [blur] applied bbox=({x1},{y1},{x2},{y2})  history={len(self.history)}")

    def undo(self):
        if len(self.history) > 1:
            self.history.pop()
            print(f"  [undo] history={len(self.history)}")

    def reset(self):
        self.history = [self.original.copy()]
        self.current_box = None
        print("  [reset]")

    def save(self):
        self.dst_path.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(self.dst_path), self.history[-1])
        print(f"  [save] {self.dst_path}")

    def run(self) -> str:
        cv2.namedWindow(self.window_name, cv2.WINDOW_NORMAL)
        cv2.setMouseCallback(self.window_name, self.on_mouse)
        while True:
            cv2.imshow(self.window_name, self.view())
            key = cv2.waitKey(20) & 0xFF
            if key in (ord("q"), 27):  # q / Esc
                self.action = "quit"
                break
            elif key in (ord("b"), ord("B")):
                self.apply_blur()
            elif key in (ord("u"), ord("U")):
                self.undo()
            elif key in (ord("r"), ord("R")):
                self.reset()
            elif key in (ord("s"), ord("S")):
                self.save()
                self.action = "next"
                break
            elif key in (ord("n"), ord("N")):
                self.action = "next"
                break
        cv2.destroyWindow(self.window_name)
        return self.action


def main():
    ap = argparse.ArgumentParser()
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--image", type=Path, help="单张图")
    g.add_argument("--dir", type=Path, help="文件夹 (递归遍历 *.png)")
    ap.add_argument("--out-dir", type=Path, default=None,
                    help="输出目录 (不给 = 覆盖原文件)")
    args = ap.parse_args()

    if args.image:
        files = [args.image]
    else:
        files = sorted(args.dir.rglob("*.png"))
        print(f"Found {len(files)} PNG files under {args.dir}")

    for i, src in enumerate(files):
        if args.out_dir:
            rel = src.relative_to(args.dir) if args.dir else Path(src.name)
            dst = args.out_dir / rel
        else:
            dst = src
        print(f"\n[{i+1}/{len(files)}] {src.name}")
        try:
            editor = Editor(src, dst)
        except FileNotFoundError:
            print(f"  SKIP (cannot read)")
            continue
        action = editor.run()
        if action == "quit":
            print("\n[quit] user requested.")
            break

    print("\n=== done ===")


if __name__ == "__main__":
    main()
