#!/usr/bin/env python3
"""Compile Rockchip 6-output DFL ONNX to RK3588 INT8 .rknn and optionally sanity-check via simulator."""

from __future__ import annotations

import argparse
import os

import cv2
import numpy as np
from rknn.api import RKNN

CLASS_NAMES = ["person", "book", "cell phone"]


def letterbox_rgb(img_bgr: np.ndarray, size: int = 640) -> np.ndarray:
    """Exact same aspect-preserving letterbox + BGR->RGB uint8 conversion as RknnYolov5Detector::detect."""
    h, w = img_bgr.shape[:2]
    ratio = min(float(size) / float(h), float(size) / float(w))
    unpad_w = int(round(float(w) * ratio))
    unpad_h = int(round(float(h) * ratio))
    dw = float(size - unpad_w) * 0.5
    dh = float(size - unpad_h) * 0.5

    top = int(round(dh - 0.1))
    bottom = size - unpad_h - top
    left = int(round(dw - 0.1))
    right = size - unpad_w - left

    if w != unpad_w or h != unpad_h:
        resized = cv2.resize(img_bgr, (unpad_w, unpad_h), interpolation=cv2.INTER_LINEAR)
    else:
        resized = img_bgr

    if top == 0 and bottom == 0 and left == 0 and right == 0:
        padded = resized
    else:
        padded = cv2.copyMakeBorder(
            resized,
            top,
            bottom,
            left,
            right,
            cv2.BORDER_CONSTANT,
            value=(114, 114, 114),
        )
    rgb = cv2.cvtColor(padded, cv2.COLOR_BGR2RGB)
    return np.ascontiguousarray(rgb, dtype=np.uint8)


def main() -> None:
    parser = argparse.ArgumentParser(description="Compile 6-output DFL ONNX to RK3588 INT8 .rknn")
    parser.add_argument("--onnx", required=True)
    parser.add_argument("--calib-txt", required=True)
    parser.add_argument("--out-rknn", required=True)
    parser.add_argument("--test-image", default="")
    args = parser.parse_args()

    out_rknn = os.path.abspath(args.out_rknn)
    os.makedirs(os.path.dirname(out_rknn), exist_ok=True)

    rknn = RKNN(verbose=False)
    try:
        ret = rknn.config(
            mean_values=[[0, 0, 0]],
            std_values=[[255, 255, 255]],
            target_platform="rk3588",
        )
        assert ret == 0, f"rknn.config failed with {ret}"

        ret = rknn.load_onnx(model=os.path.abspath(args.onnx))
        assert ret == 0, f"rknn.load_onnx failed with {ret}"

        ret = rknn.build(do_quantization=True, dataset=os.path.abspath(args.calib_txt))
        assert ret == 0, f"rknn.build failed with {ret}"

        ret = rknn.export_rknn(out_rknn)
        assert ret == 0, f"rknn.export_rknn failed with {ret}"

        if args.test_image:
            img_bgr = cv2.imread(args.test_image)
            if img_bgr is None:
                raise FileNotFoundError(f"Failed to read test image: {args.test_image}")
            rgb_640 = letterbox_rgb(img_bgr, size=640)
            ret = rknn.init_runtime()
            assert ret == 0, f"rknn.init_runtime (CPU simulator) failed with {ret}"
            outs = rknn.inference(inputs=[rgb_640], data_format="nhwc")
            assert outs is not None and len(outs) == 6, (
                f"Expected 6 simulator outputs, got {0 if outs is None else len(outs)}"
            )
            print("RKNN CPU simulator 6-output shapes & max per-class scores:")
            max_scores = [0.0, 0.0, 0.0]
            for branch in range(3):
                box_t = outs[branch * 2]
                cls_t = outs[branch * 2 + 1]
                print(f"  branch P{branch + 3}: box={box_t.shape}, cls={cls_t.shape}")
                if cls_t.ndim == 4 and cls_t.shape[1] == 3:
                    for c in range(3):
                        max_scores[c] = max(max_scores[c], float(np.max(cls_t[:, c, :, :])))
                elif cls_t.ndim == 4 and cls_t.shape[-1] == 3:
                    for c in range(3):
                        max_scores[c] = max(max_scores[c], float(np.max(cls_t[:, :, :, c])))
            for c, name in enumerate(CLASS_NAMES):
                print(f"  max simulator score [{name}]: {max_scores[c]:.4f}")
    finally:
        rknn.release()

    size_mb = os.path.getsize(out_rknn) / (1024.0 * 1024.0)
    print(f"Successfully exported RK3588 INT8 model: {out_rknn} ({size_mb:.2f} MB)")


if __name__ == "__main__":
    main()
