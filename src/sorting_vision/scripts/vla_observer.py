#!/usr/bin/env python3
"""Capture Gazebo frames and run OpenVLA predictions offline."""
import argparse
import json
import math
from pathlib import Path
from time import monotonic


def capture(args):
    import cv2
    import rclpy
    from cv_bridge import CvBridge
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from sensor_msgs.msg import Image, JointState
    from std_msgs.msg import String

    args.directory.mkdir(parents=True, exist_ok=True)
    bridge = CvBridge()
    rclpy.init()
    node = rclpy.create_node("sorting_vla_observer")
    state = {"carton": {}, "joints": None, "last": -math.inf, "count": 0}
    status_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

    def carton(msg):
        state["carton"] = json.loads(msg.data)

    def joints(msg):
        state["joints"] = {"stamp_ns": stamp_ns(msg), "names": list(msg.name),
                           "positions": list(msg.position)}

    def stamp_ns(msg):
        return msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec

    with (args.directory / "frames.jsonl").open("x") as manifest:
        def frame(msg):
            if not state["carton"] or monotonic() - state["last"] < args.interval:
                return
            index = state["count"]
            path = args.directory / f"frame_{index:05d}.png"
            if not cv2.imwrite(str(path), bridge.imgmsg_to_cv2(msg, "bgr8")):
                raise RuntimeError(f"Could not write {path}")
            manifest.write(json.dumps({"frame": path.name, "stamp_ns": stamp_ns(msg),
                                       "carton": state["carton"], "joints": state["joints"]}) + "\n")
            manifest.flush()
            state.update(last=monotonic(), count=index + 1)

        node.create_subscription(String, "/sort_manager/current_carton", carton, status_qos)
        node.create_subscription(JointState, "/joint_states", joints, qos_profile_sensor_data)
        node.create_subscription(Image, args.image_topic, frame, qos_profile_sensor_data)
        try:
            end = monotonic() + args.duration
            while rclpy.ok() and monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.1)
        except (ExternalShutdownException, KeyboardInterrupt):
            pass
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
    if not state["count"]:
        raise SystemExit("No Gazebo frames with a current carton were captured.")
    print(f'Captured {state["count"]} frames.')


def infer(args):
    if not args.model.is_dir():
        raise SystemExit("Provide a reviewed local OpenVLA checkpoint directory.")
    try:
        import torch
        from PIL import Image
        from transformers import AutoModelForVision2Seq, AutoProcessor
    except ImportError as error:
        raise SystemExit(f"OpenVLA inference dependencies unavailable: {error}") from error
    rows = [json.loads(line) for line in (args.directory / "frames.jsonl").read_text().splitlines()]
    if not rows:
        raise SystemExit("The capture manifest has no frames.")
    dtype = torch.bfloat16 if args.device.startswith("cuda") else torch.float32
    processor = AutoProcessor.from_pretrained(args.model, trust_remote_code=True, local_files_only=True)
    model = AutoModelForVision2Seq.from_pretrained(
        args.model, trust_remote_code=True, local_files_only=True, torch_dtype=dtype,
        low_cpu_mem_usage=True,
    ).to(args.device).eval()
    with (args.directory / "predictions.jsonl").open("x") as report, torch.inference_mode():
        for row in rows:
            instruction = f'pick the {row["carton"]["color"].lower()} box and place it on its color pallet'
            prompt = f"In: What action should the robot take to {instruction}?\nOut:"
            with Image.open(args.directory / row["frame"]) as image:
                inputs = processor(prompt, image.convert("RGB")).to(args.device, dtype=dtype)
            action = model.predict_action(**inputs, unnorm_key=args.unnorm_key, do_sample=False)
            values = list(map(float, action))
            if len(values) != 7 or not all(map(math.isfinite, values)):
                raise ValueError(f'{row["frame"]}: invalid OpenVLA prediction')
            report.write(json.dumps(dict(row, instruction=instruction, action=values,
                                         action_space=args.unnorm_key)) + "\n")
            report.flush()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(required=True)
    collect = modes.add_parser("capture")
    collect.add_argument("directory", type=Path)
    collect.add_argument("--image-topic", default="/conveyor_cam/image_raw")
    collect.add_argument("--duration", type=float, default=180)
    collect.add_argument("--interval", type=float, default=1.0)
    collect.set_defaults(run=capture)
    predict = modes.add_parser("infer")
    predict.add_argument("directory", type=Path)
    predict.add_argument("--model", type=Path, required=True)
    predict.add_argument("--unnorm-key", required=True)
    predict.add_argument("--device", default="cuda:0")
    predict.set_defaults(run=infer)
    args = parser.parse_args()
    if args.run == capture and not all(math.isfinite(n) and n > 0 for n in (args.duration, args.interval)):
        parser.error("Capture duration and interval must be finite and positive.")
    args.run(args)


if __name__ == "__main__":
    main()
