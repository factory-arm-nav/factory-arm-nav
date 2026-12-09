#!/usr/bin/env python3
"""Train the four-class synthetic carton inspection baseline."""
import argparse
from pathlib import Path
from shutil import copy2

import torch
from ultralytics import YOLO

ROOT = Path(__file__).resolve().parent


def save_comparison_checkpoint(trainer):
    epoch = trainer.epoch + 1
    if epoch in (5, 10, 20):
        copy2(trainer.last, Path(trainer.save_dir) / "weights" / f"epoch_{epoch:02d}.pt")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--weights", required=True, type=Path)
    parser.add_argument("--device", default="cpu")
    parser.add_argument("--threads", type=int, default=4)
    parser.add_argument("--name", default="yolov8n_640")
    args = parser.parse_args()
    if not args.weights.is_file():
        parser.error("Provide existing YOLOv8n detection weights.")
    torch.set_num_threads(args.threads)
    model = YOLO(str(args.weights))
    model.add_callback("on_model_save", save_comparison_checkpoint)
    model.train(
        data=str(ROOT / "dataset/data.yaml"), epochs=20, imgsz=640, batch=8,
        device=args.device, workers=0, seed=106, freeze=22, optimizer="AdamW",
        lr0=.001, warmup_epochs=1, mosaic=0.0, mixup=0.0,
        # Image rescaling would alter a cue for the out-of-spec size class.
        scale=0.0, translate=.04, degrees=0.0, fliplr=.5, hsv_h=.01,
        amp=False, patience=0, plots=True, verbose=False,
        project=str(ROOT / "training"), name=args.name, exist_ok=False,
    )


if __name__ == "__main__":
    main()
