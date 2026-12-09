#!/usr/bin/env python3
"""Select an inspection checkpoint on validation and score held-out cartons."""
import argparse
from collections import Counter
import json
from pathlib import Path
from time import perf_counter

import cv2
import numpy as np
import torch
from ultralytics import YOLO

ROOT = Path(__file__).resolve().parent
THRESHOLDS = (.25, .40, .55, .70, .85)
CLASSES = ("normal", "dent", "tear", "size_out_of_spec")


def intersection_over_union(box, truth):
    x, y, w, h = truth
    left, top, right, bottom = box
    intersect = max(0, min(right, x+w)-max(left, x)) * max(0, min(bottom, y+h)-max(top, y))
    return intersect / max(1, (right-left)*(bottom-top)+w*h-intersect)


def predictions(model, directory):
    rows = [json.loads(line) for line in (directory / "annotations.jsonl").read_text().splitlines()]
    recorded = []
    model.predict(str(directory / rows[0]["image"]), imgsz=640, device="cpu", verbose=False)
    for row in rows:
        image = cv2.imread(str(directory / row["image"]))
        start = perf_counter()
        result = model.predict(image, imgsz=640, conf=.05, device="cpu", verbose=False)[0]
        elapsed = (perf_counter() - start) * 1e3
        boxes = [(CLASSES[int(label)], float(confidence), coords.tolist())
                 for label, confidence, coords in zip(
                     result.boxes.cls.numpy(), result.boxes.conf.numpy(), result.boxes.xyxy.numpy())]
        recorded.append(dict(row, predictions_ms=elapsed, boxes=boxes))
    return recorded


def assess(records, normal_threshold, defect_threshold):
    output = []
    for row in records:
        candidates = [item for item in row["boxes"] if item[1] >= (normal_threshold if item[0] == "normal" else defect_threshold)
                      and intersection_over_union(item[2], row["bbox_xywh"]) >= .5]
        # If competing classes match the same carton, a defect blocks release.
        chosen = max((item for item in candidates if item[0] != "normal"),
                     key=lambda item: item[1], default=None)
        if chosen is None:
            chosen = max(candidates, key=lambda item: item[1], default=None)
        verdict = ("hold" if chosen is None else "pass" if chosen[0] == "normal" else "reject")
        output.append(dict(row, decision=verdict, selected=chosen))
    return output


def stats(rows):
    truth = Counter(row["category"] for row in rows)
    results = {label: Counter(row["decision"] for row in rows if row["category"] == label)
               for label in CLASSES}
    return {
        "total": len(rows), "normal": truth["normal"], "defects": len(rows) - truth["normal"],
        "normal_pass": results["normal"]["pass"],
        "normal_rejected": results["normal"]["reject"],
        "normal_held": results["normal"]["hold"],
        "defects_passed": sum(results[label]["pass"] for label in CLASSES[1:]),
        "defects_rejected": sum(results[label]["reject"] for label in CLASSES[1:]),
        "defects_held": sum(results[label]["hold"] for label in CLASSES[1:]),
        "correct_class": sum(bool(row["selected"]) and row["selected"][0] == row["category"] for row in rows),
        "by_class": results,
    }


def preview(rows, directory, output):
    panels = []
    for category in CLASSES:
        cases = [row for row in rows if row["category"] == category]
        cases.sort(key=lambda row: (row["selected"] is not None and row["selected"][0] == category,
                                    row["lighting_scale"]))
        tiles = []
        for row in cases[:3]:
            image = cv2.imread(str(directory / row["image"]))
            x, y, w, h = row["bbox_xywh"]
            cv2.rectangle(image, (x,y), (x+w,y+h), (190,190,190), 2)
            if row["selected"]:
                label, confidence, box = row["selected"]
                x1,y1,x2,y2 = map(round,box)
                cv2.rectangle(image, (x1,y1), (x2,y2), (85,216,122), 2)
                label = f"{label} {confidence:.2f}"
            else:
                label = "no match"
            image = cv2.resize(image, (400,300))
            cv2.rectangle(image,(0,0),(400,29),(28,27,27),-1)
            cv2.putText(image, f"{category} | {label} | {row['decision']}",
                        (8,20),cv2.FONT_HERSHEY_SIMPLEX,.46,(255,255,255),1,cv2.LINE_AA)
            tiles.append(image)
        panels.append(np.hstack(tiles))
    if not cv2.imwrite(str(output), np.vstack(panels)):
        raise OSError(f"Cannot write {output}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    args = parser.parse_args()
    torch.set_num_threads(2)
    cv2.setNumThreads(1)
    metrics = []
    for epoch in (5, 10, 20):
        weight = args.run / "weights" / f"epoch_{epoch:02d}.pt"
        model = YOLO(str(weight))
        rows = predictions(model, ROOT / "dataset/val")
        for normal_threshold in THRESHOLDS:
            for defect_threshold in THRESHOLDS:
                metrics.append(dict(stats(assess(rows, normal_threshold, defect_threshold)), epoch=epoch,
                                    normal_threshold=normal_threshold, defect_threshold=defect_threshold))
    # Minimize undetected defects first. Then retain as many normal and
    # confidently identified defective cartons as possible.
    selected = min(metrics, key=lambda m: (m["defects_passed"], -m["normal_pass"],
                                           -m["defects_rejected"], -m["correct_class"], m["epoch"]))
    weight = args.run / "weights" / f"epoch_{selected['epoch']:02d}.pt"
    directory = ROOT / "dataset/test"
    rows = assess(predictions(YOLO(str(weight)), directory),
                  selected["normal_threshold"], selected["defect_threshold"])
    final = dict(stats(rows), large_rotation=stats([r for r in rows if abs(r["yaw_from_belt_deg"]) >= 60]),
                 low_light=stats([r for r in rows if r["lighting_scale"] <= .8]),
                 inference_ms_mean=float(np.mean([r["predictions_ms"] for r in rows])))
    report = dict(selected_validation=selected, validation=metrics, test=final,
                  policy="IoU >= 0.5 against truth for this offline evaluation; no match is hold.")
    (args.run / "inspection_metrics.json").write_text(json.dumps(report, indent=2) + "\n")
    (args.run / "test_predictions.jsonl").write_text("".join(json.dumps(row) + "\n" for row in rows))
    preview(rows, directory, args.run / "test_preview.jpg")
    print(json.dumps(dict(selected=selected, test=final), indent=2))


if __name__ == "__main__":
    main()
