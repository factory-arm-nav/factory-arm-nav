#!/usr/bin/env python3
"""Real-time YOLOv8n carton defect detector (normal / dent / tear / size_out_of_spec).

Runs on /conveyor_cam/image_raw with automatic CUDA/CPU selection:
- Publishes annotated debug stream on /vision/defect_debug (sensor_msgs/Image)
- Publishes per-frame JSON verdicts on /vision/carton_quality (std_msgs/String)
- Publishes confirmed defect events (3 consecutive frames) on /sort_manager/reject_event
"""
import json
import os
import time
from pathlib import Path

import cv2
import rclpy
import torch
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

DEFECT_CLASSES = {"dent", "tear", "size_out_of_spec"}
LABEL_KO = {
    "normal": "NORMAL",
    "dent": "DEFECT: DENT",
    "tear": "DEFECT: TEAR",
    "size_out_of_spec": "DEFECT: SIZE",
}
LABEL_COLORS = {
    "normal": (60, 210, 80),
    "dent": (0, 140, 255),
    "tear": (40, 40, 255),
    "size_out_of_spec": (0, 210, 255),
}


def find_default_weights():
    candidates = [
        Path.home() / "study/factory-arm-nav/models/carton_defect_yolo.pt",
        Path(__file__).resolve().parents[3] / "models/carton_defect_yolo.pt",
        Path("/home/user1/study/factory-arm-nav/models/carton_defect_yolo.pt"),
    ]
    for p in candidates:
        if p.exists():
            return str(p)
    return ""


class CartonDefectNode(Node):
    def __init__(self):
        super().__init__("carton_defect_node")
        default_w = find_default_weights()
        weights = self.declare_parameter("weights", default_w).value
        self.conf = float(self.declare_parameter("conf", 0.35).value)
        self.confirm_frames = int(self.declare_parameter("confirm_frames", 3).value)

        if not weights or not os.path.exists(weights):
            self.get_logger().error(f"Carton defect weights not found: '{weights}'")
            raise FileNotFoundError(weights)

        from ultralytics import YOLO
        self.device = 0 if torch.cuda.is_available() else "cpu"
        if self.device == "cpu":
            torch.set_num_threads(2)
        self.model = YOLO(weights)
        self.get_logger().info(f"Loaded carton defect YOLO: {weights} (device={self.device})")

        self.bridge = CvBridge()
        self.streak_label = None
        self.streak_count = 0
        self.last_alert_at = 0.0
        self.last_infer_at = 0.0

        self.pub_quality = self.create_publisher(String, "/vision/carton_quality", 10)
        self.pub_reject = self.create_publisher(String, "/sort_manager/reject_event", 10)
        self.pub_debug = self.create_publisher(Image, "/vision/defect_debug", qos_profile_sensor_data)
        self.create_subscription(Image, "/conveyor_cam/image_raw", self.on_image, qos_profile_sensor_data)

    def on_image(self, msg: Image):
        now = time.monotonic()
        # Cap to ~12 Hz on CPU, full rate on GPU
        min_dt = 0.03 if self.device == 0 else 0.12
        if now - self.last_infer_at < min_dt:
            return
        self.last_infer_at = now

        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        res = self.model.predict(frame, imgsz=640, conf=self.conf, device=self.device, verbose=False)[0]

        best_defect = None
        best_any = None
        vis = frame.copy()

        for cls_t, conf_t, box_t in zip(res.boxes.cls, res.boxes.conf, res.boxes.xyxy):
            label = str(self.model.names[int(cls_t)])
            score = float(conf_t)
            x1, y1, x2, y2 = [int(v) for v in box_t.tolist()]
            col = LABEL_COLORS.get(label, (200, 200, 200))
            thick = 3 if label in DEFECT_CLASSES else 2
            cv2.rectangle(vis, (x1, y1), (x2, y2), col, thick)
            txt = f"{LABEL_KO.get(label, label)} {score*100:.0f}%"
            (tw, th), _ = cv2.getTextSize(txt, cv2.FONT_HERSHEY_SIMPLEX, 0.58, 2)
            ty = max(th + 8, y1 - 6)
            cv2.rectangle(vis, (x1, ty - th - 6), (x1 + tw + 8, ty + 4), col, -1)
            cv2.putText(vis, txt, (x1 + 4, ty - 2), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (15, 15, 20), 2)

            cand = (label, score, [x1, y1, x2, y2])
            if best_any is None or score > best_any[1]:
                best_any = cand
            if label in DEFECT_CLASSES and (best_defect is None or score > best_defect[1]):
                best_defect = cand

        # Top HUD bar on vision debug feed
        hud = "YOLO QUALITY GATE: ACTIVE (GPU)" if self.device == 0 else "YOLO QUALITY GATE: ACTIVE (CPU)"
        cv2.rectangle(vis, (0, 0), (vis.shape[1], 28), (15, 23, 42), -1)
        cv2.putText(vis, hud, (10, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (56, 189, 248), 2)

        chosen = best_defect or best_any
        if chosen is not None:
            label, score, box = chosen
            verdict = "reject" if label in DEFECT_CLASSES else "pass"
            self.pub_quality.publish(String(data=json.dumps({
                "stamp_ns": msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec,
                "label": label,
                "score": round(score, 3),
                "verdict": verdict,
                "box": box,
            })))
            if label in DEFECT_CLASSES:
                if label == self.streak_label:
                    self.streak_count += 1
                else:
                    self.streak_label = label
                    self.streak_count = 1
                if self.streak_count >= self.confirm_frames and now - self.last_alert_at >= 6.0:
                    self.last_alert_at = now
                    self.pub_reject.publish(String(data=json.dumps({
                        "model": f"defect_{label}",
                        "label": label,
                        "score": round(score, 3),
                        "stage": "bypass",
                    })))
                    self.get_logger().warning(f"DEFECT CONFIRMED: {label} ({score*100:.1f}%) -> bypass to reject tote")
            else:
                self.streak_label = None
                self.streak_count = 0
        else:
            self.streak_label = None
            self.streak_count = 0

        out_msg = self.bridge.cv2_to_imgmsg(vis, encoding="bgr8")
        out_msg.header = msg.header
        self.pub_debug.publish(out_msg)


def main():
    rclpy.init()
    node = CartonDefectNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

