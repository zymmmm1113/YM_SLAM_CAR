#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""批量将图片转换为灰度图。

用法（conda 888 环境）:
    ~/miniconda3/envs/888/bin/python to_gray.py [输入目录] [输出目录]

默认: 读取 photo/，输出到 photo_gray/，文件名加 _gray 后缀。
"""

import argparse
from pathlib import Path

import cv2
import numpy as np

IMG_EXTS = {".jpg", ".jpeg", ".png", ".bmp", ".tif", ".tiff", ".webp"}


def imread_unicode(path: Path):
    """cv2.imread 对中文/特殊字符路径不友好，用 imdecode 读取。"""
    data = np.fromfile(str(path), dtype=np.uint8)
    if data.size == 0:
        return None
    return cv2.imdecode(data, cv2.IMREAD_COLOR)


def imwrite_unicode(path: Path, img) -> bool:
    ok, buf = cv2.imencode(path.suffix.lower(), img)
    if not ok:
        return False
    buf.tofile(str(path))
    return True


def main() -> None:
    parser = argparse.ArgumentParser(description="批量转换图片为灰度图")
    parser.add_argument("src", nargs="?", default="photo", help="输入目录 (默认 photo)")
    parser.add_argument("dst", nargs="?", default="photo_gray", help="输出目录 (默认 photo_gray)")
    parser.add_argument("--suffix", default="_gray", help="输出文件名后缀 (默认 _gray)")
    args = parser.parse_args()

    src_dir = Path(args.src)
    dst_dir = Path(args.dst)

    if not src_dir.is_dir():
        raise SystemExit(f"输入目录不存在: {src_dir.resolve()}")

    dst_dir.mkdir(parents=True, exist_ok=True)
    files = sorted(p for p in src_dir.iterdir() if p.suffix.lower() in IMG_EXTS)
    if not files:
        raise SystemExit(f"目录 {src_dir.resolve()} 下没有找到图片")

    ok_count = 0
    for p in files:
        img = imread_unicode(p)
        if img is None:
            print(f"[跳过] 读取失败: {p}")
            continue

        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        out = dst_dir / f"{p.stem}{args.suffix}{p.suffix}"

        if imwrite_unicode(out, gray):
            ok_count += 1
            print(f"[OK] {p.name}  ->  {out}")
        else:
            print(f"[失败] 写入失败: {out}")

    print(f"\n完成: {ok_count}/{len(files)} 张图片已转为灰度图")
    print(f"输出目录: {dst_dir.resolve()}")


if __name__ == "__main__":
    main()
