#!/usr/bin/env python3
"""Local WSL RTX 4070 pipeline: YOLOv8x-Worldv2 auto-labeling, YOLOv8n 3-class fine-tuning, and Rockchip 6-output ONNX export."""

from __future__ import annotations

import argparse
import glob
import inspect
import json
import os
import random
import shutil
from typing import List, Tuple

import cv2
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import onnxruntime as ort
from PIL import Image
import torch
import torch.nn as nn
from ultralytics import YOLO, YOLOWorld

CLASS_NAMES = ["person", "book", "cell phone"]
WORLD_PROMPTS = [
    "person",
    "open book",
    "book",
    "printed book pages",
    "cell phone",
    "smartphone",
    "computer keyboard",
    "laptop",
    "computer mouse",
    "black robot gripper",
]
PROMPT_TO_CLS = {
    0: 0,  # person -> person
    1: 1,  # open book -> book
    2: 1,  # book -> book
    3: 1,  # printed book pages -> book
    4: 2,  # cell phone -> cell phone
    5: 2,  # smartphone -> cell phone
}


def letterbox_bgr(img: np.ndarray, size: int = 640) -> np.ndarray:
    """Aspect-preserving letterbox matching RknnYolov5Detector::detect."""
    h, w = img.shape[:2]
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
        resized = cv2.resize(img, (unpad_w, unpad_h), interpolation=cv2.INTER_LINEAR)
    else:
        resized = img

    if top == 0 and bottom == 0 and left == 0 and right == 0:
        return resized.copy()

    return cv2.copyMakeBorder(
        resized,
        top,
        bottom,
        left,
        right,
        cv2.BORDER_CONSTANT,
        value=(114, 114, 114),
    )


def iou_xyxy(a: List[float], b: List[float]) -> float:
    xx1, yy1 = max(a[0], b[0]), max(a[1], b[1])
    xx2, yy2 = min(a[2], b[2]), min(a[3], b[3])
    inter = max(0.0, xx2 - xx1) * max(0.0, yy2 - yy1)
    area_a = max(0.0, a[2] - a[0]) * max(0.0, a[3] - a[1])
    area_b = max(0.0, b[2] - b[0]) * max(0.0, b[3] - b[1])
    return inter / (area_a + area_b - inter + 1e-6)


GDINO_MODEL_ID = "IDEA-Research/grounding-dino-base"
GDINO_PROMPT = (
    "open book. book. smartphone. cell phone. human hand. person. "
    "computer keyboard. computer mouse."
)


class GroundingDinoTeacher:
    """Zero-shot GroundingDINO teacher with distractor & gripper suppression."""

    def __init__(self, model_id: str = GDINO_MODEL_ID) -> None:
        from transformers import AutoModelForZeroShotObjectDetection, AutoProcessor

        self.device = "cuda" if torch.cuda.is_available() else "cpu"
        self.processor = AutoProcessor.from_pretrained(model_id)
        self.model = AutoModelForZeroShotObjectDetection.from_pretrained(model_id).to(self.device).eval()
        self._post_params = set(
            inspect.signature(self.processor.post_process_grounded_object_detection).parameters.keys()
        )

    def predict_boxes(
        self,
        img: np.ndarray,
        conf: float,
        gripper_mask_ratio: float,
    ) -> List[Tuple[float, int, List[float]]]:
        h, w = img.shape[:2]
        img_area = float(max(1, h * w))
        pil_img = Image.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))

        inputs = self.processor(images=pil_img, text=GDINO_PROMPT, return_tensors="pt").to(self.device)
        with torch.no_grad():
            outputs = self.model(**inputs)

        box_thresh = min(conf, 0.22)
        post_kwargs = {
            "outputs": outputs,
            "input_ids": inputs.input_ids,
            "text_threshold": 0.20,
            "target_sizes": [(h, w)],
        }
        if "threshold" in self._post_params:
            post_kwargs["threshold"] = box_thresh
        else:
            post_kwargs["box_threshold"] = box_thresh

        res = self.processor.post_process_grounded_object_detection(**post_kwargs)[0]
        raw_labels = res.get("text_labels", res.get("labels", []))
        scores = res["scores"].detach().cpu().tolist()
        boxes = res["boxes"].detach().cpu().tolist()

        distractor_boxes: List[List[float]] = []
        candidates: List[Tuple[float, int, List[float]]] = []
        for raw_label, score_val, box_vals in zip(raw_labels, scores, boxes):
            label = str(raw_label).strip().lower()
            score = float(score_val)
            x1, y1, x2, y2 = [float(v) for v in box_vals]
            box = [x1, y1, x2, y2]
            area_ratio = (max(0.0, x2 - x1) * max(0.0, y2 - y1)) / img_area

            if "keyboard" in label or "mouse" in label:
                if score >= 0.25:
                    distractor_boxes.append(box)
                continue

            if "book" in label:
                if score >= max(conf, 0.25) and area_ratio <= 0.85:
                    candidates.append((score, 1, box))
            elif "phone" in label:
                cy_norm = 0.5 * (y1 + y2) / float(h)
                if cy_norm >= gripper_mask_ratio or (y2 / float(h) >= 0.92 and y1 / float(h) >= 0.60):
                    continue
                if score >= max(conf, 0.32) and area_ratio <= 0.55:
                    candidates.append((score, 2, box))
            elif "hand" in label or "person" in label:
                if score >= max(conf, 0.48) and area_ratio <= 0.45:
                    ix1 = max(0, min(w - 1, int(round(x1))))
                    iy1 = max(0, min(h - 1, int(round(y1))))
                    ix2 = max(0, min(w, int(round(x2))))
                    iy2 = max(0, min(h, int(round(y2))))
                    if iy2 <= iy1 or ix2 <= ix1:
                        continue
                    crop = img[iy1:iy2, ix1:ix2]
                    if float(crop.mean()) < 40.0:
                        continue
                    candidates.append((score, 0, box))

        book_boxes = [(s, b) for s, c, b in candidates if c == 1]
        filtered: List[Tuple[float, int, List[float]]] = []
        for score, cls_id, box in candidates:
            if any(iou_xyxy(box, d_box) > 0.45 for d_box in distractor_boxes):
                continue
            if cls_id == 2 and any(
                b_score >= score * 0.75 and iou_xyxy(box, b_box) > 0.60
                for b_score, b_box in book_boxes
            ):
                continue
            filtered.append((score, cls_id, box))

        filtered.sort(key=lambda x: x[0], reverse=True)
        kept: List[Tuple[float, int, List[float]]] = []
        for score, cls_id, box in filtered:
            if any(k_cls == cls_id and iou_xyxy(k_box, box) > 0.50 for _, k_cls, k_box in kept):
                continue
            kept.append((score, cls_id, box))
        return kept


def predict_teacher(
    teacher: object,
    img: np.ndarray,
    conf: float,
    gripper_mask_ratio: float,
) -> List[Tuple[float, int, List[float]]]:
    """Run open-vocab teacher inference, suppress bottom gripper false phones (ISS-005), and per-class NMS."""
    if isinstance(teacher, GroundingDinoTeacher):
        return teacher.predict_boxes(img, conf=conf, gripper_mask_ratio=gripper_mask_ratio)

    assert isinstance(teacher, YOLOWorld)
    h, _ = img.shape[:2]
    res = teacher.predict(img, conf=conf, iou=0.45, verbose=False)[0]

    raw_boxes: List[Tuple[float, int, List[float]]] = []
    if res.boxes is not None:
        for b in res.boxes:
            p_id = int(b.cls.item())
            if p_id not in PROMPT_TO_CLS:
                continue
            cls_id = PROMPT_TO_CLS[p_id]
            score = float(b.conf.item())
            x1, y1, x2, y2 = [float(v) for v in b.xyxy[0].tolist()]
            cy_norm = 0.5 * (y1 + y2) / float(h)
            if cls_id == 2 and (cy_norm >= gripper_mask_ratio or (y2 / h >= 0.92 and y1 / h >= 0.60)):
                continue
            raw_boxes.append((score, cls_id, [x1, y1, x2, y2]))

    raw_boxes.sort(key=lambda x: x[0], reverse=True)
    kept: List[Tuple[float, int, List[float]]] = []
    for score, cls_id, box in raw_boxes:
        if any(k_cls == cls_id and iou_xyxy(k_box, box) > 0.50 for _, k_cls, k_box in kept):
            continue
        kept.append((score, cls_id, box))
    return kept


def draw_annotations(
    img: np.ndarray,
    boxes: List[Tuple[float, int, List[float]]],
    empty_label: str | None = None,
) -> np.ndarray:
    vis = img.copy()
    palette = [(255, 180, 0), (0, 220, 0), (0, 120, 255)]
    for score, cls_id, (x1, y1, x2, y2) in boxes:
        color = palette[cls_id % len(palette)]
        cv2.rectangle(vis, (int(x1), int(y1)), (int(x2), int(y2)), color, 2)
        cv2.putText(
            vis,
            f"{CLASS_NAMES[cls_id]} {score:.2f}",
            (int(x1), max(22, int(y1) - 6)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            color,
            2,
        )
    if not boxes and empty_label:
        cv2.putText(
            vis,
            empty_label,
            (16, 36),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.9,
            (0, 140, 255),
            2,
        )
    return vis


def load_teacher(teacher_name: str, weights_dir: str) -> object:
    if teacher_name == "grounding-dino":
        return GroundingDinoTeacher(GDINO_MODEL_ID)
    weights_path = os.path.join(os.path.expanduser(weights_dir), "yolov8x-worldv2.pt")
    teacher = YOLOWorld(weights_path)
    teacher.set_classes(WORLD_PROMPTS)
    return teacher


def cmd_smoke_teacher(args: argparse.Namespace) -> None:
    img = cv2.imread(args.image)
    if img is None:
        raise FileNotFoundError(f"Failed to read input image: {args.image}")

    teacher = load_teacher(args.teacher, args.weights_dir)
    kept = predict_teacher(teacher, img, conf=args.conf, gripper_mask_ratio=args.gripper_mask_ratio)

    print(f"Teacher smoke test on {args.image} (conf>={args.conf}): {len(kept)} detections")
    for score, cls_id, box in kept:
        rounded = [round(v, 1) for v in box]
        print(f"  - {CLASS_NAMES[cls_id]} ({score:.3f}): {rounded}")

    vis = draw_annotations(img, kept, empty_label="EMPTY (0 dets)")
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    cv2.imwrite(args.out, vis)
    print(f"Saved preview: {args.out}")


def make_dark_synthetic(img: np.ndarray, rng: random.Random, np_rng: np.random.Generator) -> np.ndarray:
    """Create a synthetic dim-bedside illumination copy while preserving pixel geometry."""
    scale = rng.uniform(0.32, 0.55)
    dark = img.astype(np.float32) * scale + np_rng.normal(0.0, 4.0, size=img.shape).astype(np.float32)
    return np.clip(dark, 0.0, 255.0).astype(np.uint8)


def collect_images(dirs: List[str]) -> List[str]:
    imgs: List[str] = []
    for d in dirs:
        if not d:
            continue
        abs_d = os.path.abspath(d)
        imgs.extend(
            sorted(
                p
                for p in glob.glob(os.path.join(abs_d, "**", "*"), recursive=True)
                if p.lower().endswith((".jpg", ".jpeg", ".png"))
            )
        )
    return imgs


def cmd_label(args: argparse.Namespace) -> None:
    raw_dirs = args.raw_dir if isinstance(args.raw_dir, list) else [args.raw_dir]
    all_pos_imgs = collect_images(raw_dirs)
    all_neg_imgs = collect_images([args.neg_dir] if args.neg_dir else [])
    if len(all_pos_imgs) < 15:
        raise RuntimeError(f"Too few raw positive images ({len(all_pos_imgs)}) across {raw_dirs}; expected >= 15")

    work_dir = os.path.abspath(args.work_dir)
    shutil.rmtree(os.path.join(work_dir, "images"), ignore_errors=True)
    shutil.rmtree(os.path.join(work_dir, "labels"), ignore_errors=True)
    for split in ("train", "val"):
        os.makedirs(os.path.join(work_dir, "images", split), exist_ok=True)
        os.makedirs(os.path.join(work_dir, "labels", split), exist_ok=True)

    rng = random.Random(42)
    np_rng = np.random.default_rng(42)

    shuffled_pos = list(all_pos_imgs)
    rng.shuffle(shuffled_pos)
    val_pos_count = max(4, int(len(shuffled_pos) * args.val_ratio))
    val_pos_set = set(shuffled_pos[:val_pos_count])

    shuffled_neg = list(all_neg_imgs)
    rng.shuffle(shuffled_neg)
    val_neg_count = max(2, int(len(shuffled_neg) * args.val_ratio)) if shuffled_neg else 0
    val_neg_set = set(shuffled_neg[:val_neg_count])

    teacher = load_teacher(args.teacher, args.weights_dir)
    stats = {
        "total_images": 0,
        "train": 0,
        "val": 0,
        "person": 0,
        "book": 0,
        "cell_phone": 0,
        "empty_neg": 0,
        "dark_aug": 0,
    }
    cls_stat_key = {0: "person", 1: "book", 2: "cell_phone"}
    pos_records: List[np.ndarray] = []
    dark_records: List[np.ndarray] = []
    neg_records: List[np.ndarray] = []
    train_items: List[Tuple[str, np.ndarray, List[str], List[Tuple[float, int, List[float]]], bool]] = []

    img_counter = 0

    def write_sample(
        split: str,
        stem: str,
        image: np.ndarray,
        label_lines: List[str],
        boxes: List[Tuple[float, int, List[float]]],
        is_neg: bool,
        tag_empty: str,
    ) -> None:
        dst_img = os.path.join(work_dir, "images", split, f"{stem}.jpg")
        dst_lbl = os.path.join(work_dir, "labels", split, f"{stem}.txt")
        cv2.imwrite(dst_img, image)
        with open(dst_lbl, "w", encoding="utf-8") as f:
            for line in label_lines:
                f.write(line + "\n")

        stats["total_images"] += 1
        stats[split] += 1
        for _, cls_id, _ in boxes:
            stats[cls_stat_key[cls_id]] += 1
        if not boxes:
            stats["empty_neg"] += 1

        vis = draw_annotations(image, boxes, empty_label=tag_empty)
        rgb = cv2.cvtColor(vis, cv2.COLOR_BGR2RGB)
        if is_neg:
            neg_records.append(rgb)
        else:
            pos_records.append(rgb)

    for img_path in shuffled_pos:
        split = "val" if img_path in val_pos_set else "train"
        img = cv2.imread(img_path)
        if img is None:
            continue
        h, w = img.shape[:2]
        kept = predict_teacher(teacher, img, conf=args.conf, gripper_mask_ratio=args.gripper_mask_ratio)

        label_lines: List[str] = []
        for _, cls_id, (x1, y1, x2, y2) in kept:
            cx = ((x1 + x2) * 0.5) / float(w)
            cy = ((y1 + y2) * 0.5) / float(h)
            bw = (x2 - x1) / float(w)
            bh = (y2 - y1) / float(h)
            label_lines.append(f"{cls_id} {cx:.6f} {cy:.6f} {bw:.6f} {bh:.6f}")

        stem = f"img_{img_counter:04d}"
        img_counter += 1
        write_sample(split, stem, img, label_lines, kept, is_neg=not kept, tag_empty="EMPTY NEG")
        if split == "train":
            train_items.append((stem, img, label_lines, kept, not kept))

    for img_path in shuffled_neg:
        split = "val" if img_path in val_neg_set else "train"
        img = cv2.imread(img_path)
        if img is None:
            continue
        stem = f"neg_{img_counter:04d}"
        img_counter += 1
        write_sample(split, stem, img, [], [], is_neg=True, tag_empty="EMPTY NEG (FORCED)")
        if split == "train":
            train_items.append((stem, img, [], [], True))

    if args.dark_aug_ratio > 0.0 and train_items:
        n_dark = max(1, int(round(len(train_items) * args.dark_aug_ratio)))
        dark_indices = set(rng.sample(range(len(train_items)), min(n_dark, len(train_items))))
        for idx in sorted(dark_indices):
            stem, img, label_lines, kept, _ = train_items[idx]
            dark_img = make_dark_synthetic(img, rng, np_rng)
            dark_stem = f"{stem}_dark"
            dst_img = os.path.join(work_dir, "images", "train", f"{dark_stem}.jpg")
            dst_lbl = os.path.join(work_dir, "labels", "train", f"{dark_stem}.txt")
            cv2.imwrite(dst_img, dark_img)
            with open(dst_lbl, "w", encoding="utf-8") as f:
                for line in label_lines:
                    f.write(line + "\n")
            stats["total_images"] += 1
            stats["train"] += 1
            stats["dark_aug"] += 1
            for _, cls_id, _ in kept:
                stats[cls_stat_key[cls_id]] += 1
            if not kept:
                stats["empty_neg"] += 1
            vis = draw_annotations(dark_img, kept, empty_label="EMPTY NEG (DARK)")
            dark_records.append(cv2.cvtColor(vis, cv2.COLOR_BGR2RGB))

    yaml_path = os.path.join(work_dir, "data.yaml")
    with open(yaml_path, "w", encoding="utf-8") as f:
        f.write(
            f"path: {work_dir}\n"
            "train: images/train\n"
            "val: images/val\n"
            "names:\n"
            "  0: person\n"
            "  1: book\n"
            "  2: cell phone\n"
        )

    def pick_even(records: List[np.ndarray], k: int) -> List[np.ndarray]:
        if not records or k <= 0:
            return []
        indices = np.linspace(0, len(records) - 1, num=min(k, len(records)), dtype=int).tolist()
        return [records[i] for i in indices]

    preview_items: List[np.ndarray] = []
    preview_items.extend(pick_even(pos_records, 8))
    preview_items.extend(pick_even(dark_records, 4))
    preview_items.extend(pick_even(neg_records, 4))
    if len(preview_items) < 16:
        remaining = 16 - len(preview_items)
        preview_items.extend(pick_even(pos_records, remaining))
    preview_items = preview_items[:16]

    cols = 4
    rows = max(1, (len(preview_items) + cols - 1) // cols)
    fig, axes = plt.subplots(rows, cols, figsize=(16, 4 * rows))
    axes = np.array(axes).reshape(-1)
    for ax, im in zip(axes, preview_items):
        ax.imshow(im)
        ax.axis("off")
    for ax in axes[len(preview_items) :]:
        ax.axis("off")
    plt.tight_layout()
    preview_path = os.path.join(work_dir, "preview_autolabels.jpg")
    plt.savefig(preview_path, dpi=120)
    plt.close(fig)

    print("Auto-label stats:", json.dumps(stats, ensure_ascii=False))
    print(f"Dataset YAML: {yaml_path}")
    print(f"Preview grid: {preview_path}")


class RockchipDetectHead(nn.Module):
    """Replace Ultralytics Detect head to export exact 6-tensor Rockchip DFL ONNX outputs."""

    def __init__(self, orig_detect: nn.Module) -> None:
        super().__init__()
        self.nl = orig_detect.nl
        self.cv2 = orig_detect.cv2
        self.cv3 = orig_detect.cv3
        self.f = orig_detect.f
        self.i = orig_detect.i
        self.type = orig_detect.type

    def forward(self, x):  # type: ignore[override]
        outs = []
        for i in range(self.nl):
            outs.append(self.cv2[i](x[i]))
            outs.append(torch.sigmoid(self.cv3[i](x[i])))
        return tuple(outs)


def cmd_train_export_onnx(args: argparse.Namespace) -> None:
    work_dir = os.path.abspath(args.work_dir)
    yaml_path = os.path.join(work_dir, "data.yaml")
    if not os.path.exists(yaml_path):
        raise FileNotFoundError(f"Missing {yaml_path}; run label first")

    base_weights = os.path.join(os.path.expanduser(args.weights_dir), "yolov8n.pt")
    runs_dir = os.path.join(work_dir, "runs")
    model = YOLO(base_weights)
    model.train(
        data=yaml_path,
        epochs=args.epochs,
        imgsz=args.imgsz,
        batch=args.batch,
        device=args.device,
        patience=0,
        mosaic=1.0,
        degrees=25.0,
        translate=0.15,
        scale=0.50,
        fliplr=0.50,
        hsv_h=0.015,
        hsv_s=0.60,
        hsv_v=0.70,
        erasing=0.20,
        workers=4,
        project=runs_dir,
        name="luma_3cls",
        exist_ok=True,
    )

    best_pt = os.path.join(runs_dir, "luma_3cls", "weights", "best.pt")
    if not os.path.exists(best_pt):
        raise FileNotFoundError(f"Training did not produce best.pt at {best_pt}")

    val_model = YOLO(best_pt)
    metrics = val_model.val(data=yaml_path, imgsz=args.imgsz, device=args.device)
    print(f"Val mAP50={metrics.box.map50:.4f}, mAP50-95={metrics.box.map:.4f}")
    ap50_per_cls = getattr(metrics.box, "ap50", None)
    names = getattr(metrics, "names", {})
    if ap50_per_cls is not None:
        for cls_idx, val in enumerate(ap50_per_cls):
            cls_name = names.get(cls_idx, str(cls_idx)) if isinstance(names, dict) else str(cls_idx)
            print(f"  - class[{cls_idx}] {cls_name} AP50={float(val):.4f}")

    pt_model = YOLO(best_pt).model.eval().cpu()
    pt_model.model[-1] = RockchipDetectHead(pt_model.model[-1])

    out_onnx = os.path.abspath(args.out_onnx)
    os.makedirs(os.path.dirname(out_onnx), exist_ok=True)
    dummy = torch.zeros(1, 3, args.imgsz, args.imgsz)
    export_kwargs = {
        "opset_version": 12,
        "input_names": ["images"],
        "output_names": ["box_p3", "cls_p3", "box_p4", "cls_p4", "box_p5", "cls_p5"],
        "do_constant_folding": True,
    }
    if "dynamo" in inspect.signature(torch.onnx.export).parameters:
        export_kwargs["dynamo"] = False

    torch.onnx.export(pt_model, dummy, out_onnx, **export_kwargs)

    sess = ort.InferenceSession(out_onnx, providers=["CPUExecutionProvider"])
    ort_outs = sess.run(None, {"images": np.zeros((1, 3, args.imgsz, args.imgsz), dtype=np.float32)})
    expected_shapes = [
        (1, 64, 80, 80),
        (1, 3, 80, 80),
        (1, 64, 40, 40),
        (1, 3, 40, 40),
        (1, 64, 20, 20),
        (1, 3, 20, 20),
    ]
    print("ONNX 6-output verification:")
    for meta, arr in zip(sess.get_outputs(), ort_outs):
        print(f"  {meta.name}: {tuple(arr.shape)}")
    assert len(ort_outs) == 6, f"Expected 6 outputs, got {len(ort_outs)}"
    if args.imgsz == 640:
        for arr, exp in zip(ort_outs, expected_shapes):
            assert tuple(arr.shape) == exp, f"Shape mismatch: got {tuple(arr.shape)}, expected {exp}"

    train_imgs = sorted(glob.glob(os.path.join(work_dir, "images", "train", "*.jpg")))
    if not train_imgs:
        raise RuntimeError("No training images found for INT8 calibration dataset")
    n_calib = min(50, len(train_imgs))
    calib_indices = np.linspace(0, len(train_imgs) - 1, num=n_calib, dtype=int).tolist()
    calib_dir = os.path.join(work_dir, "calib_640")
    shutil.rmtree(calib_dir, ignore_errors=True)
    os.makedirs(calib_dir, exist_ok=True)

    calib_txt = os.path.join(work_dir, "calib_dataset.txt")
    with open(calib_txt, "w", encoding="utf-8") as f:
        for i, src_idx in enumerate(calib_indices):
            src_img = cv2.imread(train_imgs[src_idx])
            if src_img is None:
                continue
            lb = letterbox_bgr(src_img, size=args.imgsz)
            dst_calib = os.path.join(calib_dir, f"calib_{i:03d}.jpg")
            cv2.imwrite(dst_calib, lb)
            f.write(os.path.abspath(dst_calib) + "\n")

    print(f"Exported ONNX: {out_onnx}")
    print(f"Calibration dataset ({n_calib} letterboxed 640x640 frames): {calib_txt}")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Luma local training & Rockchip ONNX exporter")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_smoke = sub.add_parser("smoke-teacher", help="Run open-vocab teacher smoke test on one frame")
    p_smoke.add_argument("--image", required=True)
    p_smoke.add_argument("--out", required=True)
    p_smoke.add_argument("--weights-dir", required=True)
    p_smoke.add_argument("--teacher", choices=["grounding-dino", "yolo-world"], default="grounding-dino")
    p_smoke.add_argument("--conf", type=float, default=0.25)
    p_smoke.add_argument("--gripper-mask-ratio", type=float, default=0.78)
    p_smoke.set_defaults(func=cmd_smoke_teacher)

    p_lbl = sub.add_parser("label", help="Auto-label raw frames into YOLO dataset + preview grid")
    p_lbl.add_argument("--raw-dir", action="append", required=True)
    p_lbl.add_argument("--neg-dir", default="")
    p_lbl.add_argument("--work-dir", required=True)
    p_lbl.add_argument("--weights-dir", required=True)
    p_lbl.add_argument("--teacher", choices=["grounding-dino", "yolo-world"], default="grounding-dino")
    p_lbl.add_argument("--conf", type=float, default=0.25)
    p_lbl.add_argument("--gripper-mask-ratio", type=float, default=0.78)
    p_lbl.add_argument("--val-ratio", type=float, default=0.15)
    p_lbl.add_argument("--dark-aug-ratio", type=float, default=0.40)
    p_lbl.set_defaults(func=cmd_label)

    p_tr = sub.add_parser("train-export-onnx", help="Fine-tune YOLOv8n 3-cls and export Rockchip ONNX")
    p_tr.add_argument("--work-dir", required=True)
    p_tr.add_argument("--weights-dir", required=True)
    p_tr.add_argument("--out-onnx", required=True)
    p_tr.add_argument("--epochs", type=int, default=60)
    p_tr.add_argument("--batch", type=int, default=16)
    p_tr.add_argument("--imgsz", type=int, default=640)
    p_tr.add_argument("--device", default="0")
    p_tr.set_defaults(func=cmd_train_export_onnx)
    return parser


def main() -> None:
    parser = build_parser()
    args = parser.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()
