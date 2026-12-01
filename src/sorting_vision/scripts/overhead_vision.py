#!/usr/bin/env python3
"""Week-one overhead detector for the standalone sorting bench."""

import json
import math

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

try:
    from factory_interfaces.msg import BoxDetection
except ModuleNotFoundError as exc:
    if exc.name != "factory_interfaces":
        raise
    BoxDetection = None


COLOR_RANGES = {
    "BLUE": ((95, 135),),
    "RED": ((0, 10), (170, 179)),
    "GREEN": ((36, 90),),
    "YELLOW": ((17, 35),),
}


def pixel_to_world(pixel, intrinsics):
    u, v = pixel
    fx, fy, cx, cy = intrinsics
    # Project onto the carton top (0.55 m belt + 0.12 m carton), not the belt.
    depth = 1.55 - 0.67
    return (0.75 - (v - cy) * depth / fy, 0.90 - (u - cx) * depth / fx)


def detect(image, intrinsics):
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    for color, ranges in COLOR_RANGES.items():
        mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
        for lower, upper in ranges:
            mask |= cv2.inRange(hsv, (lower, 85, 45), (upper, 255, 255))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            if cv2.contourArea(contour) < 800:
                continue
            rect = cv2.minAreaRect(contour)
            corners = cv2.boxPoints(rect)
            # Derive yaw from the long edge in world coordinates. OpenCV's
            # rectangle angle changes convention when width and height swap.
            edges = list(zip(corners, np.roll(corners, -1, axis=0)))
            start, end = max(edges, key=lambda edge: np.linalg.norm(edge[1] - edge[0]))
            ax, ay = pixel_to_world(start, intrinsics)
            bx, by = pixel_to_world(end, intrinsics)
            x, y = pixel_to_world(rect[0], intrinsics)
            yield {
                "color": color,
                "position": {"x": x, "y": y, "z": 0.67},
                "yaw": math.atan2(by - ay, bx - ax) % math.pi,
                "center_px": [float(value) for value in rect[0]],
            }, corners


class OverheadVision(Node):
    def __init__(self):
        super().__init__("overhead_vision")
        self.bridge = CvBridge()
        self.intrinsics = None
        self.tracks = {}
        self.next_id = 1
        self.previous_stamp = None
        self.create_subscription(CameraInfo, "/conveyor_cam/camera_info",
                                 self.read_intrinsics, qos_profile_sensor_data)
        self.create_subscription(Image, "/conveyor_cam/image_raw",
                                 self.process_image, qos_profile_sensor_data)
        self.output = self.create_publisher(String, "/sorting_bench/detections", 10)
        self.shared_output = (
            self.create_publisher(BoxDetection, "/vision/detections", 10)
            if BoxDetection is not None else None
        )
        self.debug = self.create_publisher(Image, "/vision/debug_image", qos_profile_sensor_data)

    def read_intrinsics(self, info):
        if info.k[0] > 0 and info.k[4] > 0:
            self.intrinsics = (info.k[0], info.k[4], info.k[2], info.k[5])

    def track(self, detections, stamp):
        if self.previous_stamp is not None and stamp < self.previous_stamp:
            self.tracks.clear()
        self.previous_stamp = stamp
        self.tracks = {
            track_id: entry for track_id, entry in self.tracks.items()
            if stamp - entry[1] <= 0.5
        }
        pairs = []
        for index, detection in enumerate(detections):
            point = detection["position"]
            for track_id, (old_point, _, color) in self.tracks.items():
                if color != detection["color"]:
                    continue
                distance = math.hypot(point["x"] - old_point["x"], point["y"] - old_point["y"])
                if distance <= 0.08:
                    pairs.append((distance, index, track_id))
        # Match closest detections first and consume each ID at most once per frame.
        matches = {}
        assigned = set()
        for _, index, track_id in sorted(pairs):
            if index not in matches and track_id not in assigned:
                matches[index] = track_id
                assigned.add(track_id)
        for index, detection in enumerate(detections):
            track_id = matches.get(index)
            point = detection["position"]
            velocity = {"x": 0.0, "y": 0.0, "z": 0.0}
            if track_id is None:
                track_id = self.next_id
                self.next_id += 1
            else:
                old_point, old_stamp, _ = self.tracks[track_id]
                elapsed = stamp - old_stamp
                if elapsed > 0:
                    velocity = {axis: (point[axis] - old_point[axis]) / elapsed for axis in velocity}
            self.tracks[track_id] = (point, stamp, detection["color"])
            detection["track_id"] = track_id
            detection["velocity"] = velocity

    def publish_shared_detections(self, detections, timestamp, stamp):
        for detection in detections:
            message = BoxDetection()
            message.header.stamp = timestamp
            message.header.frame_id = "world"
            message.color = detection["color"]
            message.track_id = detection["track_id"]
            message.yaw = detection["yaw"]
            # HSV classification is a rule, with no calibrated probability.
            message.confidence = 1.0
            for axis in ("x", "y", "z"):
                setattr(message.position, axis, detection["position"][axis])
                setattr(message.velocity, axis, detection["velocity"][axis])
            if message.velocity.y < -0.01 and message.position.y >= 0.35:
                eta_ns = round((stamp + (0.35 - message.position.y) / message.velocity.y) * 1e9)
                message.eta.sec, message.eta.nanosec = divmod(eta_ns, 1_000_000_000)
            self.shared_output.publish(message)

    def process_image(self, message):
        if self.intrinsics is None:
            return
        image = self.bridge.imgmsg_to_cv2(message, desired_encoding="bgr8").copy()
        timestamp = message.header.stamp
        stamp = timestamp.sec + timestamp.nanosec / 1e9
        results = list(detect(image, self.intrinsics))
        detections = [detection for detection, _ in results]
        self.track(detections, stamp)
        for detection, corners in results:
            cv2.polylines(image, [corners.astype(np.int32)], True, (255, 255, 255), 2)
            center = tuple(round(value) for value in detection["center_px"])
            label = f"{detection['color']} #{detection['track_id']}"
            cv2.putText(image, label, center, cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
        if self.shared_output is not None:
            self.publish_shared_detections(detections, timestamp, stamp)
        # Preserve the original bench topic for local inspection and scripts.
        self.output.publish(String(data=json.dumps({
            "frame_id": "world",
            "stamp": {"sec": timestamp.sec, "nanosec": timestamp.nanosec},
            "detections": detections,
        })))
        debug_image = self.bridge.cv2_to_imgmsg(image, encoding="bgr8")
        debug_image.header = message.header
        self.debug.publish(debug_image)


def main():
    rclpy.init()
    node = OverheadVision()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
