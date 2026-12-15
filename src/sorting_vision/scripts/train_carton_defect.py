#!/usr/bin/env python3
"""Generate domain-matched overhead conveyor carton defect dataset and train YOLOv8n/YOLO11n on CUDA/CPU.

Classes match carton_quality.py exactly:
  0: normal
  1: dent            (crushed corner + dark diagonal crease)
  2: tear            (jagged dark-brown corrugated rip + peeled flap)
  3: size_out_of_spec (oversized 290x190 mm carton)
"""
import argparse
import json
import math
import os
import random
import shutil
import time
from pathlib import Path

import cv2
import numpy as np
import torch

CLASSES = ["normal", "dent", "tear", "size_out_of_spec"]

# Gazebo carton colors in BGR (matching sorting_bench.sdf)
CARTON_BGR = {
    "BLUE": (215, 35, 15),
    "RED": (20, 22, 215),
    "GREEN": (38, 175, 20),
    "YELLOW": (18, 200, 232),
}


def draw_rotated_box(img, cx, cy, w, h, angle_deg, bgr, defect_type="normal", rng=None):
    """Draw a realistic overhead Gazebo-style carton with optional 3D defect features."""
    if rng is None:
        rng = random.Random()
    rad = math.radians(angle_deg)
    c, s = math.cos(rad), math.sin(rad)

    def to_pt(lx, ly):
        return (int(round(cx + lx * c - ly * s)), int(round(cy + lx * s + ly * c)))

    # Slight brightness jitter per scene
    scale = rng.uniform(0.76, 1.18)
    col = tuple(int(np.clip(v * scale + rng.uniform(-10, 10), 10, 252)) for v in bgr)
    dark_col = tuple(int(v * 0.62) for v in col)

    # Drop shadow on belt
    sh_pts = np.array([to_pt(-w/2 + 5, -h/2 + 5), to_pt(w/2 + 5, -h/2 + 5),
                       to_pt(w/2 + 5, h/2 + 5), to_pt(-w/2 + 5, h/2 + 5)], dtype=np.int32)
    cv2.fillPoly(img, [sh_pts], (26, 28, 32))

    # Main carton top face
    if defect_type == "dent":
        # Crushed/indented corner + warped edge
        corner = rng.choice([0, 1, 2, 3])
        pts_local = [(-w/2, -h/2), (w/2, -h/2), (w/2, h/2), (-w/2, h/2)]
        dx = w * rng.uniform(0.18, 0.28)
        dy = h * rng.uniform(0.22, 0.34)
        px, py = pts_local[corner]
        pts_local[corner] = (px - math.copysign(dx, px), py - math.copysign(dy, py))
        poly = np.array([to_pt(x, y) for x, y in pts_local], dtype=np.int32)
        cv2.fillPoly(img, [poly], col)
        cv2.polylines(img, [poly], True, dark_col, 2)

        # Dark crushed indentation shadow wedge + crease band
        cr_cx, cr_cy = pts_local[corner]
        crease = np.array([
            to_pt(cr_cx, cr_cy),
            to_pt(cr_cx + math.copysign(w * 0.35, -px), cr_cy),
            to_pt(cr_cx * 0.35, cr_cy * 0.35),
            to_pt(cr_cx, cr_cy + math.copysign(h * 0.42, -py)),
        ], dtype=np.int32)
        cv2.fillPoly(img, [crease], (28, 30, 36))
        # Secondary diagonal crush crease across top
        cv2.line(img, to_pt(-w * 0.32, -h * 0.15), to_pt(w * 0.30, h * 0.24), (22, 24, 28), rng.randint(4, 7))
        cv2.line(img, to_pt(-w * 0.28, -h * 0.10), to_pt(w * 0.26, h * 0.28), dark_col, 2)
        all_pts = np.vstack([poly, crease])
    else:
        pts_local = [(-w/2, -h/2), (w/2, -h/2), (w/2, h/2), (-w/2, h/2)]
        poly = np.array([to_pt(x, y) for x, y in pts_local], dtype=np.int32)
        cv2.fillPoly(img, [poly], col)
        cv2.polylines(img, [poly], True, dark_col, 2)
        all_pts = poly

    if defect_type == "tear":
        # Jagged dark-brown corrugated cardboard rip across the top + dark cavity
        rip_y = rng.uniform(-h * 0.12, h * 0.12)
        rip_outer = [
            to_pt(-w * 0.42, rip_y - h * 0.16),
            to_pt(-w * 0.12, rip_y - h * 0.24),
            to_pt(w * 0.18, rip_y - h * 0.14),
            to_pt(w * 0.44, rip_y - h * 0.20),
            to_pt(w * 0.40, rip_y + h * 0.20),
            to_pt(w * 0.10, rip_y + h * 0.24),
            to_pt(-w * 0.20, rip_y + h * 0.15),
            to_pt(-w * 0.44, rip_y + h * 0.18),
        ]
        rip_inner = [
            to_pt(-w * 0.34, rip_y - h * 0.08),
            to_pt(0.0, rip_y - h * 0.13),
            to_pt(w * 0.34, rip_y - h * 0.07),
            to_pt(w * 0.32, rip_y + h * 0.09),
            to_pt(-0.04 * w, rip_y + h * 0.12),
            to_pt(-w * 0.35, rip_y + h * 0.08),
        ]
        # Kraft cardboard tear border (BGR) + dark inner cavity
        cv2.fillPoly(img, [np.array(rip_outer, dtype=np.int32)], (44, 72, 118))
        cv2.fillPoly(img, [np.array(rip_inner, dtype=np.int32)], (18, 24, 34))
        # Peeled torn flap sticking slightly out
        flap = np.array([
            to_pt(-w * 0.10, rip_y - h * 0.18),
            to_pt(w * 0.28, rip_y - h * 0.48),
            to_pt(w * 0.46, rip_y - h * 0.34),
            to_pt(w * 0.24, rip_y - h * 0.10),
        ], dtype=np.int32)
        cv2.fillPoly(img, [flap], (58, 92, 146))
        cv2.polylines(img, [flap], True, (24, 34, 48), 2)
        all_pts = np.vstack([all_pts, flap])

    elif defect_type == "size_out_of_spec":
        # Oversized carton with kraft packing straps clearly visible
        strap1 = np.array([to_pt(-w * 0.26, -h/2), to_pt(-w * 0.18, -h/2),
                           to_pt(-w * 0.18, h/2), to_pt(-w * 0.26, h/2)], dtype=np.int32)
        strap2 = np.array([to_pt(w * 0.18, -h/2), to_pt(w * 0.26, -h/2),
                           to_pt(w * 0.26, h/2), to_pt(w * 0.18, h/2)], dtype=np.int32)
        cv2.fillPoly(img, [strap1], (48, 76, 112))
        cv2.fillPoly(img, [strap2], (48, 76, 112))

    x0 = max(0, int(all_pts[:, 0].min()) - 2)
    y0 = max(0, int(all_pts[:, 1].min()) - 2)
    x1 = min(img.shape[1] - 1, int(all_pts[:, 0].max()) + 2)
    y1 = min(img.shape[0] - 1, int(all_pts[:, 1].max()) + 2)
    return x0, y0, x1, y1


def render_scene(defect_type, rng):
    """Render a 640x480 overhead conveyor camera image + YOLO label."""
    W, H = 640, 480
    # Factory epoxy floor background
    floor_v = rng.randint(68, 98)
    img = np.full((H, W, 3), (floor_v + 6, floor_v + 2, floor_v), dtype=np.uint8)

    # Conveyor belt strip across center (horizontal in conveyor_cam)
    belt_y0 = rng.randint(105, 130)
    belt_y1 = belt_y0 + rng.randint(225, 250)
    belt_v = rng.randint(36, 54)
    cv2.rectangle(img, (0, belt_y0), (W, belt_y1), (belt_v + 4, belt_v + 2, belt_v), -1)
    # Metallic conveyor rails
    cv2.rectangle(img, (0, belt_y0 - 12), (W, belt_y0), (112, 116, 122), -1)
    cv2.rectangle(img, (0, belt_y1), (W, belt_y1 + 12), (112, 116, 122), -1)

    labels = []
    if defect_type != "empty":
        # Normal carton ~108x70 px at 0.88m depth; oversized ~156x102 px
        if defect_type == "size_out_of_spec":
            bw = rng.uniform(146, 168)
            bh = rng.uniform(94, 112)
        else:
            bw = rng.uniform(98, 116)
            bh = rng.uniform(64, 78)

        cx = rng.uniform(110, 530)
        cy = rng.uniform(belt_y0 + bh * 0.58, belt_y1 - bh * 0.58)
        angle = rng.uniform(-18, 18) + rng.choice([0, 90])
        bgr = CARTON_BGR[rng.choice(list(CARTON_BGR.keys()))]
        x0, y0, x1, y1 = draw_rotated_box(img, cx, cy, bw, bh, angle, bgr, defect_type, rng)
        cls_id = CLASSES.index(defect_type)
        xc = ((x0 + x1) / 2.0) / W
        yc = ((y0 + y1) / 2.0) / H
        nw = (x1 - x0) / W
        nh = (y1 - y0) / H
        labels.append(f"{cls_id} {xc:.6f} {yc:.6f} {nw:.6f} {nh:.6f}")

    # Mild sensor noise + slight blur for realism
    if rng.random() < 0.7:
        noise = np.random.normal(0, rng.uniform(1.5, 4.5), img.shape).astype(np.float32)
        img = np.clip(img.astype(np.float32) + noise, 0, 255).astype(np.uint8)
    if rng.random() < 0.35:
        img = cv2.GaussianBlur(img, (3, 3), 0)

    return img, labels


def build_dataset(root: Path, n_train=400, n_val=80, n_test=80, seed=42):
    rng = random.Random(seed)
    np.random.seed(seed)
    if root.exists():
        shutil.rmtree(root)
    splits = [("train", n_train), ("val", n_val), ("test", n_test)]
    for sp, per_cls in splits:
        (root / "images" / sp).mkdir(parents=True, exist_ok=True)
        (root / "labels" / sp).mkdir(parents=True, exist_ok=True)
        idx = 0
        for cls_name in CLASSES + ["empty"]:
            count = per_cls if cls_name != "empty" else max(20, per_cls // 2)
            for _ in range(count):
                img, labels = render_scene(cls_name, rng)
                stem = f"{sp}_{cls_name}_{idx:04d}"
                cv2.imwrite(str(root / "images" / sp / f"{stem}.jpg"), img, [cv2.IMWRITE_JPEG_QUALITY, 92])
                (root / "labels" / sp / f"{stem}.txt").write_text("\n".join(labels))
                idx += 1
    data_yaml = root / "data.yaml"
    data_yaml.write_text(
        f"path: {root}\n"
        f"train: images/train\n"
        f"val: images/val\n"
        f"test: images/test\n"
        f"names:\n"
        + "".join(f"  {i}: {name}\n" for i, name in enumerate(CLASSES))
    )
    return data_yaml


def evaluate(model, test_root: Path, device):
    imgs = sorted((test_root / "images" / "test").glob("*.jpg"))
    stats = {
        "defect_total": 0, "defect_blocked": 0, "defect_passed": 0, "defect_hold": 0,
        "normal_total": 0, "normal_passed": 0, "normal_false_reject": 0,
        "empty_total": 0, "empty_fp": 0,
    }
    t0 = time.perf_counter()
    for p in imgs:
        stem = p.stem
        res = model.predict(str(p), imgsz=640, conf=0.25, device=device, verbose=False)[0]
        preds = [(model.names[int(c)], float(s)) for c, s in zip(res.boxes.cls, res.boxes.conf)]
        top = max(preds, key=lambda x: x[1])[0] if preds else None
        if "_empty_" in stem:
            stats["empty_total"] += 1
            if preds:
                stats["empty_fp"] += 1
        elif "_normal_" in stem:
            stats["normal_total"] += 1
            if top == "normal":
                stats["normal_passed"] += 1
            else:
                stats["normal_false_reject"] += 1
        else:
            stats["defect_total"] += 1
            if top in ("dent", "tear", "size_out_of_spec"):
                stats["defect_blocked"] += 1
            elif top == "normal":
                stats["defect_passed"] += 1
            else:
                stats["defect_hold"] += 1
    dt = time.perf_counter() - t0
    stats["test_images"] = len(imgs)
    stats["infer_fps"] = round(len(imgs) / max(dt, 1e-6), 1)
    stats["defect_block_rate"] = round(100.0 * stats["defect_blocked"] / max(1, stats["defect_total"]), 1)
    stats["normal_pass_rate"] = round(100.0 * stats["normal_passed"] / max(1, stats["normal_total"]), 1)
    return stats


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--epochs", type=int, default=15)
    ap.add_argument("--out", default="/home/user1/study/factory-arm-nav/models/carton_defect_yolo.pt")
    args = ap.parse_args()

    from ultralytics import YOLO
    device = 0 if torch.cuda.is_available() else "cpu"
    print(f"Training carton defect YOLO on device={device} (CUDA={torch.cuda.is_available()})")

    ds_root = Path("/tmp/carton_defect_dataset")
    data_yaml = build_dataset(ds_root)
    print(f"Dataset ready at {ds_root}")

    base_weights = "/home/user1/study/factory-arm-nav/models/yolov8n.pt"
    if not os.path.exists(base_weights):
        base_weights = "yolov8n.pt"
    model = YOLO(base_weights)
    model.train(
        data=str(data_yaml),
        epochs=args.epochs,
        imgsz=640,
        batch=32 if device == 0 else 8,
        device=device,
        workers=4,
        project="/tmp/carton_defect_runs",
        name="yolov8n_defect",
        exist_ok=True,
        verbose=False,
    )
    best_pt = Path("/tmp/carton_defect_runs/yolov8n_defect/weights/best.pt")
    out_pt = Path(args.out)
    out_pt.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(best_pt, out_pt)

    trained = YOLO(str(out_pt))
    stats = evaluate(trained, ds_root, device)
    metrics_path = out_pt.with_name("carton_defect_metrics.json")
    metrics_path.write_text(json.dumps(stats, indent=2, ensure_ascii=False))
    print("SAVED:", out_pt)
    print("METRICS:", json.dumps(stats, ensure_ascii=False))


if __name__ == "__main__":
    main()

