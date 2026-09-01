"""生成三频四步相移结构光条纹BMP图案

基于 MATLAB 参考代码 m_make_phase_shift_patterns.m:
  I(x) = A + B * cos(2*pi*x/T + 2*pi*k/N)

三频外差法: 频率 {70, 64, 59}, 每频4步相移, 垂直(V)+水平(H)双方向
共24张条纹图 + 1张全白参考图

参数:
  分辨率: 1280 x 720 (DLP3010 原生)
  相移步数: N = 4
  频率: f = 70, 64, 59 (周期数)
"""

import numpy as np
import cv2
import os
import sys

WIDTH = 1280
HEIGHT = 720
STEPS = 4
A = 127.5
B = 127.5
FREQUENCIES = [70, 64, 59]

OUTPUT_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "patterns_4step")


def make_vertical_pattern(freq, k, width=WIDTH, height=HEIGHT):
    x = np.arange(width, dtype=np.float64)
    phase = 2.0 * np.pi * freq * x / width + 2.0 * np.pi * k / STEPS
    gray = (A + B * np.cos(phase)).clip(0, 255).astype(np.uint8)
    return np.tile(gray, (height, 1))


def make_horizontal_pattern(freq, k, width=WIDTH, height=HEIGHT):
    y = np.arange(height, dtype=np.float64)
    phase = 2.0 * np.pi * freq * y / height + 2.0 * np.pi * k / STEPS
    gray = (A + B * np.cos(phase)).clip(0, 255).astype(np.uint8)
    return np.tile(gray.reshape(height, 1), (1, width))


def make_white(width=WIDTH, height=HEIGHT):
    return np.full((height, width), 255, dtype=np.uint8)


def save_bmp(img, idx, output_dir):
    bgr = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    fname = f"{idx:02d}.bmp"
    fpath = os.path.join(output_dir, fname)
    cv2.imwrite(fpath, bgr)
    return fname


def main():
    output_dir = sys.argv[1] if len(sys.argv) > 1 else OUTPUT_DIR
    os.makedirs(output_dir, exist_ok=True)

    print(f"[生成] 三频四步相移条纹")
    print(f"  分辨率: {WIDTH} x {HEIGHT}")
    print(f"  频率: {FREQUENCIES}")
    print(f"  相移步数: {STEPS}")
    print(f"  输出目录: {output_dir}")
    print()

    idx = 0

    for freq in FREQUENCIES:
        for k in range(STEPS):
            img = make_vertical_pattern(freq, k)
            fname = save_bmp(img, idx, output_dir)
            print(f"  [{idx:2d}] V f={freq:2d} k={k}  -> {fname}  [{img.min()}, {img.max()}]")
            idx += 1

    for freq in FREQUENCIES:
        for k in range(STEPS):
            img = make_horizontal_pattern(freq, k)
            fname = save_bmp(img, idx, output_dir)
            print(f"  [{idx:2d}] H f={freq:2d} k={k}  -> {fname}  [{img.min()}, {img.max()}]")
            idx += 1

    white = make_white()
    fname = save_bmp(white, idx, output_dir)
    print(f"  [{idx:2d}] WHITE          -> {fname}  [255, 255]")
    idx += 1

    print()
    print(f"[完成] 共生成 {idx} 张 BMP (12 V + 12 H + 1 白图), 保存在: {output_dir}")


if __name__ == "__main__":
    main()
