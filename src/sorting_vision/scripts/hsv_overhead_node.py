#!/usr/bin/env python3
"""Week-one overhead detector for the standalone sorting bench."""

import json
import math
import os
from statistics import median
from time import monotonic

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float64, String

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
BELT_X_MIN, BELT_X_MAX = 0.55, 0.95
ETA_LINE_Y = 0.35
ETA_CALIBRATION_MIN_Y, ETA_CALIBRATION_MAX_Y = 0.50, 0.75
ETA_Y_SCALE, ETA_Y_OFFSET = 1.06224, -0.05045
TRACK_TIMEOUT_S = 1.05
TRACK_RECOVERY_TIMEOUT_S = 1.25


def recent_y_speed(samples):
    # Median slopes suppress a single contour-center jump. Ignore short
    # baselines so pixel jitter does not dominate the speed estimate.
    if len(samples) < 3:
        return None
    slopes = [(y1 - y0) / (t1 - t0) for i, (t1, y1) in enumerate(samples)
              for t0, y0 in samples[:i] if t1 - t0 >= 0.19]
    return median(slopes) if slopes else None


def arrival_time(stamp, raw_y, raw_speed, calibrate):
    if raw_speed is None:
        return None
    y, speed = raw_y, raw_speed
    if calibrate and ETA_CALIBRATION_MIN_Y <= raw_y <= ETA_CALIBRATION_MAX_Y:
        # Fit on independent Gazebo pose data near the forecast horizon.
        # Only ETA uses the correction. The published pick pose stays raw.
        y = ETA_Y_SCALE * raw_y + ETA_Y_OFFSET
        speed = ETA_Y_SCALE * raw_speed
    if speed < -0.01 and y >= ETA_LINE_Y:
        return stamp + (ETA_LINE_Y - y) / speed
    return None


def pixel_to_world(pixel, intrinsics, camera_y=0.90):
    u, v = pixel
    fx, fy, cx, cy = intrinsics
    # Project onto the carton top (0.55 m belt + 0.12 m carton), not the belt.
    depth = 1.55 - 0.67
    return (0.75 - (v - cy) * depth / fy, camera_y - (u - cx) * depth / fx)


def detect(image, intrinsics, camera_y=0.90):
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
            ax, ay = pixel_to_world(start, intrinsics, camera_y)
            bx, by = pixel_to_world(end, intrinsics, camera_y)
            x, y = pixel_to_world(rect[0], intrinsics, camera_y)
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
        self.y_history = {}
        self.next_id = 1
        self.previous_stamp = None
        self.track_diagnostics = os.environ.get("SORTING_TRACK_DIAGNOSTICS") == "1"
        self.belt_command = (0.0, float("-inf"))
        self.camera_y = self.declare_parameter("camera_y", 0.90).value
        self.station_stop_recovery = self.declare_parameter("station_stop_recovery", False).value
        self.belt_only = self.declare_parameter("belt_only", True).value
        self.calibrate_eta = self.declare_parameter("calibrate_eta", True).value
        diagnostics = self.declare_parameter("timing_diagnostics", False).value
        self.timing = (
            self.create_publisher(String, "/sorting_bench/vision_timing", 10)
            if diagnostics else None
        )
        self.create_subscription(CameraInfo, "/conveyor_cam/camera_info",
                                 self.read_intrinsics, qos_profile_sensor_data)
        self.create_subscription(Image, "/conveyor_cam/image_raw",
                                 self.process_image, qos_profile_sensor_data)
        self.create_subscription(Float64, "/conveyor/cmd_vel", self.read_belt_command, 10)
        self.output = self.create_publisher(String, "/sorting_bench/detections", 10)
        self.shared_output = (
            self.create_publisher(BoxDetection, "/vision/detections", 10)
            if BoxDetection is not None else None
        )
        self.debug = self.create_publisher(Image, "/vision/debug_image", qos_profile_sensor_data)
        self.preview = self.create_publisher(Image, "/vision/gui_preview", qos_profile_sensor_data)
        paired = self.declare_parameter("publish_inspection_image", False).value
        self.inspection_image = (
            self.create_publisher(Image, "/vision/inspection_image", 4) if paired else None
        )

    def read_intrinsics(self, info):
        if info.k[0] > 0 and info.k[4] > 0:
            self.intrinsics = (info.k[0], info.k[4], info.k[2], info.k[5])

    def read_belt_command(self, message):
        self.belt_command = (message.data, monotonic())

    def track(self, detections, stamp):
        if self.previous_stamp is not None and stamp < self.previous_stamp:
            if self.track_diagnostics:
                self.get_logger().info(f"RGB tracking clock reversed: {self.previous_stamp:.6f} -> {stamp:.6f}")
            self.tracks.clear()
            self.y_history.clear()
        self.previous_stamp = stamp
        if self.track_diagnostics:
            for track_id, (point, last_stamp, color, _) in self.tracks.items():
                if stamp - last_stamp > TRACK_RECOVERY_TIMEOUT_S:
                    self.get_logger().info(
                        f"RGB track expired: id={track_id} color={color} stamp={stamp:.6f} "
                        f"last_stamp={last_stamp:.6f} last_position={point}"
                    )
        self.tracks = {
            track_id: entry for track_id, entry in self.tracks.items()
            if stamp - entry[1] <= TRACK_RECOVERY_TIMEOUT_S
        }
        self.y_history = {track_id: history for track_id, history in self.y_history.items()
                          if track_id in self.tracks}
        pairs = []
        checks = {} if self.track_diagnostics else None
        belt_speed, belt_received_at = self.belt_command
        belt_known = monotonic() - belt_received_at < 1.5
        belt_running = belt_known and 0.025 <= belt_speed <= 0.25
        for index, detection in enumerate(detections):
            point = detection["position"]
            for track_id, (old_point, old_stamp, color, speed) in self.tracks.items():
                if color != detection["color"]:
                    continue
                elapsed = stamp - old_stamp
                unique = (sum(d["color"] == color for d in detections) == 1
                          and sum(entry[2] == color for entry in self.tracks.values()) == 1)
                lateral_gap = abs(point["x"] - old_point["x"])
                late = elapsed > TRACK_TIMEOUT_S
                # Beyond normal expiry, allow only a unique match backed by
                # a fresh belt command and tight cross-belt alignment.
                if late and (not belt_known or not unique or lateral_gap > 0.02):
                    continue
                predicted_y, limit = old_point["y"], 0.08
                if elapsed > 0.5:
                    # At the commanded stop, the old speed overpredicts travel
                    # across a frame gap. Accept only a unique forward match at
                    # the stop station inside the old speed's travel envelope.
                    moved_y = old_point["y"] - point["y"]
                    if (self.station_stop_recovery and belt_known and abs(belt_speed) < .001
                            and unique and lateral_gap <= .02 and abs(point["y"]) <= .18
                            and speed is not None and -.25 <= speed <= -.025
                            and -.005 <= moved_y <= -speed * elapsed + .015):
                        pairs.append((lateral_gap, index, track_id))
                        continue
                    # Recover a mature moving track after a short gap only
                    # near its predicted position and in the same direction.
                    if speed is None or not -0.25 <= speed <= -0.025 or point["y"] > predicted_y:
                        # Frame gaps around belt start can erase the speed fit.
                        # Allow slight centroid jitter upstream while bounding the
                        # downstream travel by the commanded belt speed.
                        moved_y = predicted_y - point["y"]
                        starting = belt_running and -0.01 <= moved_y <= belt_speed * elapsed + 0.02
                        stopped = belt_known and abs(belt_speed) < 0.001 and abs(moved_y) <= 0.01
                        if ((starting or stopped) and (speed is None or abs(speed) < 0.025)
                                and lateral_gap <= 0.02 and unique):
                            pairs.append((lateral_gap, index, track_id))
                            if checks is not None:
                                self.get_logger().info(
                                    f"RGB {'belt-start' if starting else 'stopped-belt'} recovery: "
                                    f"id={track_id} gap_s={elapsed:.3f} "
                                    f"old_y={predicted_y:.4f} new_y={point['y']:.4f} belt_mps={belt_speed:.3f}"
                                )
                            continue
                        if checks is not None:
                            checks.setdefault(index, []).append({
                                "id": track_id, "gap_s": elapsed, "old_position": old_point,
                                "speed_y": speed, "belt_mps": belt_speed, "belt_command_fresh": belt_known,
                                "reason": "recovery_motion_gate",
                            })
                        continue
                    predicted_y += speed * elapsed
                    limit = 0.025 if late else 0.04
                distance = math.hypot(point["x"] - old_point["x"], point["y"] - predicted_y)
                if checks is not None:
                    checks.setdefault(index, []).append({
                        "id": track_id, "gap_s": elapsed, "old_position": old_point,
                        "predicted_y": predicted_y, "distance_m": distance, "limit_m": limit,
                        "reason": "eligible" if distance <= limit else "distance_gate",
                    })
                if distance <= limit:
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
            previous_speed = None
            if track_id is None:
                track_id = self.next_id
                self.next_id += 1
                # Log new assignments without affecting the matching order or thresholds.
                if checks is not None:
                    self.get_logger().info("RGB new track: " + json.dumps({
                        "id": track_id, "color": detection["color"], "stamp": stamp,
                        "position": point, "candidates": checks.get(index, []),
                    }))
            else:
                old_point, old_stamp, _, previous_speed = self.tracks[track_id]
                elapsed = stamp - old_stamp
                if elapsed > 0:
                    velocity = {axis: (point[axis] - old_point[axis]) / elapsed for axis in velocity}
            history = [(t, y) for t, y in self.y_history.get(track_id, ())
                       if 0 < stamp - t <= 0.51]
            history.append((stamp, point["y"]))
            speed = recent_y_speed(history)
            self.y_history[track_id] = history
            # A dropped frame can leave only two samples in the window.
            # Retain established motion for ID recovery if the newest
            # displacement corroborates it. ETA still requires a fresh fit.
            track_speed = speed
            if (track_speed is None and previous_speed is not None
                    and abs(velocity["y"] - previous_speed) <= 0.025):
                track_speed = previous_speed
            self.tracks[track_id] = (point, stamp, detection["color"], track_speed)
            detection["eta"] = arrival_time(stamp, point["y"], speed, self.calibrate_eta)
            detection["track_id"] = track_id
            detection["velocity"] = velocity

    def publish_shared_detections(self, detections, timestamp):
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
            if detection["eta"] is not None:
                eta_ns = round(detection["eta"] * 1e9)
                message.eta.sec, message.eta.nanosec = divmod(eta_ns, 1_000_000_000)
            if self.timing is not None:
                published_ns = self.get_clock().now().nanoseconds
            self.shared_output.publish(message)
            if self.timing is not None:
                self.timing.publish(String(data=json.dumps({
                    "capture_ns": timestamp.sec * 1_000_000_000 + timestamp.nanosec,
                    "publish_ns": published_ns, "track_id": message.track_id,
                })))

    def process_image(self, message):
        if self.intrinsics is None:
            return
        image = self.bridge.imgmsg_to_cv2(message, desired_encoding="bgr8").copy()
        timestamp = message.header.stamp
        stamp = timestamp.sec + timestamp.nanosec / 1e9
        results = list(detect(image, self.intrinsics, self.camera_y))
        if self.belt_only:
            # Drop off-belt contours before creating or updating track IDs.
            results = [(detection, corners) for detection, corners in results
                       if BELT_X_MIN <= detection["position"]["x"] <= BELT_X_MAX]
        detections = [detection for detection, _ in results]
        self.track(detections, stamp)
        if self.inspection_image is not None and detections:
            # Forward the original, unannotated frame that produced these tracks.
            self.inspection_image.publish(message)
        if self.shared_output is not None:
            self.publish_shared_detections(detections, timestamp)
        # Preserve the original bench topic for local inspection and scripts.
        self.output.publish(String(data=json.dumps({
            "frame_id": "world",
            "stamp": {"sec": timestamp.sec, "nanosec": timestamp.nanosec},
            "detections": detections,
        })))
        debug_requested = self.debug.get_subscription_count() > 0
        preview_requested = self.preview.get_subscription_count() > 0
        if not (debug_requested or preview_requested):
            return
        for detection, corners in results:
            cv2.polylines(image, [corners.astype(np.int32)], True, (255, 255, 255), 2)
            center = tuple(round(value) for value in detection["center_px"])
            label = f"{detection['color']} #{detection['track_id']}"
            cv2.putText(image, label, center, cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
        if debug_requested:
            debug_image = self.bridge.cv2_to_imgmsg(image, encoding="bgr8")
            debug_image.header = message.header
            self.debug.publish(debug_image)
        if preview_requested:
            # Preserve the tracking overlay while reducing the GUI payload.
            preview = cv2.resize(image, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA)
            preview_image = self.bridge.cv2_to_imgmsg(preview, encoding="bgr8")
            preview_image.header = message.header
            self.preview.publish(preview_image)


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
