#!/usr/bin/env python3
"""Generate labeled synthetic carton inspection images over Gazebo backgrounds."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
import random

import cv2
import numpy as np

WIDTH, HEIGHT = 640, 480
COLORS = {"blue": (190, 70, 42), "red": (42, 48, 196),
          "green": (53, 153, 53), "yellow": (37, 186, 211)}
CLASSES = ("normal", "dent", "tear", "size_out_of_spec")
SPLITS = {"train": ("train", 32, 481), "val": ("val", 8, 2077),
          "test": ("robust", 8, 9389)}
NOMINAL = (0.20, 0.13, 0.12)


def background(source):
    rows = [json.loads(line) for line in (source / "frames.jsonl").read_text().splitlines()]
    samples = []
    for index in np.linspace(0, len(rows) - 1, 20, dtype=int):
        row = rows[index]
        image = cv2.imread(str(source / row["image"]))
        if image is None or image.shape[:2] != (HEIGHT, WIDTH):
            raise ValueError(f"Invalid Gazebo image: {row['image']}")
        image = image.astype(np.float32)
        mask = np.zeros((HEIGHT, WIDTH), np.uint8)
        for item in row["truth"]:
            cv2.fillConvexPoly(mask, np.round(item["corners"]).astype(np.int32), 1)
        mask = cv2.dilate(mask, np.ones((43, 43), np.uint8))
        image[mask != 0] = np.nan
        samples.append(image)
    stack = np.stack(samples)
    import warnings
    with warnings.catch_warnings():
        warnings.filterwarnings("ignore", message="All-NaN slice encountered")
        base = np.nanmedian(stack, axis=0)
        belt = np.nanmedian(base[140:337], axis=(0, 1))
    base = np.where(np.isnan(base), belt, base).astype(np.uint8)
    # Remove residual colors from unlabeled or partially visible source
    # cartons on the belt. Preserve the scene outside the belt for context.
    strip = base[138:342]
    chroma = strip.max(axis=2) - strip.min(axis=2)
    strip[chroma > 12] = np.clip(belt, 0, 255).astype(np.uint8)
    return base


def polygon(image, points, color):
    cv2.fillPoly(image, [np.rint(points).astype(np.int32)], color)


def dimensions(rng, category):
    if category != "size_out_of_spec":
        return tuple(value * rng.uniform(.985, 1.015) for value in NOMINAL)
    length, width, height = NOMINAL
    if rng.random() < .5:
        length *= rng.choice((rng.uniform(.68, .80), rng.uniform(1.22, 1.43)))
    else:
        width *= rng.choice((rng.uniform(.65, .80), rng.uniform(1.24, 1.46)))
    return length, width, height * rng.uniform(.76, 1.24)


def render(base, rng, category, color, rotation_bin):
    length, width, height = dimensions(rng, category)
    yaw = rng.uniform(rotation_bin * 30, (rotation_bin + 1) * 30) * rng.choice((-1, 1))
    theta = math.radians(yaw)
    rotate = np.array([[math.cos(theta), -math.sin(theta)],
                       [math.sin(theta), math.cos(theta)]])
    center = np.array([rng.uniform(-.28, .28), rng.uniform(-.09, .09)])
    board = np.array([[-.5, -.5], [.5, -.5], [.5, .5], [-.5, .5]])
    local = board.copy()
    crease = None
    if category == "dent":
        # Collapse one corner into an irregular cut instead of painting a spot.
        corner = int(rng.integers(4))
        before, after = board[(corner - 1) % 4], board[(corner + 1) % 4]
        original = board[corner]
        a = original + (before - original) * rng.uniform(.16, .38)
        b = original + (after - original) * rng.uniform(.14, .39)
        middle = original * rng.uniform(.43, .64)
        local = np.vstack((board[:corner], a, middle, b, board[corner + 1:]))
        crease = np.vstack((a, middle, b, original * .25))
    size = np.array([length, width])
    cx, cy = 320., 240.
    focal = 510.4

    def project(points, z):
        xy = (points * size) @ rotate.T + center
        return xy * (focal / (.88 + .12 - z)) + np.array([cx, cy])

    face = project(local, height)
    floor = project(board, 0)
    reference = project(board, height)
    image = base.astype(np.float32).copy()
    lighting = rng.uniform(.65, 1.08)
    light_x = np.linspace(rng.uniform(.88, 1.12), rng.uniform(.88, 1.12), WIDTH)[None, :, None]
    image *= lighting * light_x
    image = np.clip(image, 0, 255).astype(np.uint8)
    shadow = np.zeros((HEIGHT, WIDTH), np.uint8)
    polygon(shadow, floor + rng.uniform(2, 8, 2), 70)
    shadow = cv2.GaussianBlur(shadow, (17, 17), 4)
    image = np.clip(image.astype(np.float32) * (1 - shadow[..., None] / 255), 0, 255).astype(np.uint8)
    shade = np.array(COLORS[color]) * lighting * rng.uniform(.83, 1.13, 3)

    carton_mask = np.zeros((HEIGHT, WIDTH), np.uint8)
    panel_mask = np.zeros_like(carton_mask)
    defect_mask = np.zeros_like(carton_mask)
    # The convex hull fills the visible wall projection. Overlay the top afterwards.
    hull = cv2.convexHull(np.rint(np.vstack((floor, face))).astype(np.int32))
    polygon(carton_mask, hull, 255)
    wall = np.clip(shade * .60, 0, 255).astype(int)
    image[carton_mask != 0] = wall
    polygon(panel_mask, face, 255)
    texture = rng.normal(0, 2.1, (HEIGHT, WIDTH, 1))
    fibers = rng.normal(0, 1.4, (HEIGHT, 1, 1))
    top = np.clip(shade + texture + fibers, 0, 255).astype(np.uint8)
    image[panel_mask != 0] = top[panel_mask != 0]
    if crease is not None:
        dent = project(crease, height)
        polygon(defect_mask, dent, 1)
        polygon(image, dent, tuple(np.clip(shade * .69, 0, 255).astype(int).tolist()))
        cv2.polylines(image, [np.round(dent[:3]).astype(np.int32)], False,
                      tuple(np.clip(shade * .47, 0, 255).astype(int).tolist()), 2, cv2.LINE_AA)
    if category == "tear":
        # Irregular tear with dark opening and exposed board fibers on the edges.
        center_tear = rng.uniform(-.26, .26, 2)
        stretch = rng.uniform(.13, .34)
        angles = np.linspace(0, 2 * math.pi, 13, endpoint=False)
        radial = rng.uniform(.35, 1, len(angles))
        hole = center_tear + np.column_stack((np.cos(angles), .5 * np.sin(angles))) * radial[:, None] * stretch
        tip = project(hole, height)
        polygon(defect_mask, tip, 2)
        polygon(image, tip, (20, 20, 24))
        cv2.polylines(image, [np.rint(tip).astype(np.int32)], True, (68, 97, 127), 1, cv2.LINE_AA)
    defect_mask[panel_mask == 0] = 0

    y, x = np.where(carton_mask)
    bbox = [int(x.min()), int(y.min()), int(x.max() - x.min() + 1), int(y.max() - y.min() + 1)]
    defect_y, defect_x = np.where(defect_mask)
    defect_bbox = ([int(defect_x.min()), int(defect_y.min()),
                    int(defect_x.max()-defect_x.min()+1), int(defect_y.max()-defect_y.min()+1)]
                   if len(defect_x) else None)
    return image, defect_mask, {
        "category": category, "color": color, "bbox_xywh": bbox, "defect_bbox_xywh": defect_bbox,
        "reference_obb_px": np.round(reference, 2).tolist(),
        "visible_top_polygon_px": np.round(face, 2).tolist(),
        "dimensions_mm": [round(v * 1000, 1) for v in (length, width, height)],
        "yaw_from_belt_deg": round(yaw, 2), "lighting_scale": round(lighting, 3),
    }


def generate(d106, output):
    output.mkdir(parents=True, exist_ok=True)
    audit = {}
    for split, (background_split, per_cell, seed) in SPLITS.items():
        base = background(d106 / background_split)
        stem = output / split
        for folder in ("images", "labels", "masks"):
            (stem / folder).mkdir(parents=True, exist_ok=True)
        rng = np.random.default_rng(seed)
        cases = [(category, color, j % 3) for category in CLASSES for color in COLORS
                 for j in range(per_cell)]
        random.Random(seed).shuffle(cases)
        counts = Counter()
        with (stem / "annotations.jsonl").open("w") as annotations:
            for index, (category, color, rotation_bin) in enumerate(cases):
                name = f"{split}_{index:04d}"
                image, mask, row = render(base, rng, category, color, rotation_bin)
                if not cv2.imwrite(str(stem / "images" / f"{name}.jpg"), image,
                                   [cv2.IMWRITE_JPEG_QUALITY, 93]):
                    raise OSError("Cannot write image")
                if not cv2.imwrite(str(stem / "masks" / f"{name}.png"), mask):
                    raise OSError("Cannot write mask")
                x, y, w, h = row["bbox_xywh"]
                values = ((x + w / 2) / WIDTH, (y + h / 2) / HEIGHT, w / WIDTH, h / HEIGHT)
                (stem / "labels" / f"{name}.txt").write_text(
                    f"{CLASSES.index(category)} " + " ".join(f"{v:.7f}" for v in values) + "\n")
                row.update(image=f"images/{name}.jpg", mask=f"masks/{name}.png",
                           label=f"labels/{name}.txt", source_background=background_split)
                annotations.write(json.dumps(row) + "\n")
                counts[category] += 1
        audit[split] = {"images": len(cases), "per_class": dict(counts), "seed": seed}
    names = "\n".join(f"  {index}: {label}" for index, label in enumerate(CLASSES))
    (output / "data.yaml").write_text(
        f"path: {output.resolve()}\ntrain: train/images\nval: val/images\ntest: test/images\nnames:\n{names}\n")
    (output / "summary.json").write_text(json.dumps({"splits": audit, "classes": CLASSES}, indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument("--output", type=Path, default=Path(__file__).resolve().parent / "dataset")
    args = parser.parse_args()
    generate(args.source, args.output)
