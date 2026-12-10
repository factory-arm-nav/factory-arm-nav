#!/usr/bin/env python3
"""Associate overhead or wrist YOLO results with Gazebo HSV carton tracks."""
import argparse
from collections import OrderedDict
import json
import math

from cv_bridge import CvBridge
from factory_interfaces.msg import BoxDetection
from geometry_msgs.msg import Point, PointStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformException, TransformListener
from rclpy.time import Time

from hsv_overhead_node import pixel_to_world

CLASSES = {"normal", "dent", "tear", "size_out_of_spec"}


def stamp_ns(header):
    return header.stamp.sec * 10**9 + header.stamp.nanosec


class CartonQuality(Node):
    def __init__(self, weights, camera="overhead", overhead_y=0.90):
        super().__init__(f"carton_quality_{camera}")
        self.camera = camera
        self.overhead_y = overhead_y
        self.tracks = OrderedDict()
        self.wrist_stamp = None
        if camera == "wrist":
            self.tf = Buffer()
            self.listener = TransformListener(self.tf, self)
            self.create_timer(.05, self.process_wrist_frames)
        import torch
        from ultralytics import YOLO

        torch.set_num_threads(2)
        self.model = YOLO(weights)
        if set(self.model.names.values()) != CLASSES:
            raise ValueError("This checkpoint must detect the four carton quality classes.")
        self.bridge = CvBridge()
        self.frames = OrderedDict()
        self.pending = OrderedDict()
        self.last_stamp = None
        self.boxes = []
        self.intrinsics = None
        prefix = "/wrist_cam" if camera == "wrist" else "/conveyor_cam"
        topic = "/vision/carton_quality_wrist" if camera == "wrist" else "/vision/carton_quality"
        self.results = self.create_publisher(String, topic, 10)
        self.create_subscription(CameraInfo, f"{prefix}/camera_info", self.receive_info,
                                 qos_profile_sensor_data)
        self.create_subscription(Image, f"{prefix}/image_raw", self.receive_image,
                                 qos_profile_sensor_data)
        self.create_subscription(BoxDetection, "/vision/detections", self.receive_track, 10)

    def receive_info(self, message):
        if message.k[0] and message.k[4]:
            self.intrinsics = (message.k[0], message.k[4], message.k[2], message.k[5])

    def receive_image(self, image):
        stamp = stamp_ns(image.header)
        self.frames[stamp] = image
        if len(self.frames) > 12:
            self.frames.popitem(last=False)
        if self.camera == "wrist":
            return
        for track in self.pending.pop(stamp, {}).values():
            self.inspect(track)

    def receive_track(self, message):
        if message.header.frame_id != "world":
            return
        stamp = stamp_ns(message.header)
        if self.camera == "wrist":
            self.tracks[stamp, message.track_id] = message
            if len(self.tracks) > 96:
                self.tracks.popitem(last=False)
            return
        if stamp in self.frames:
            self.inspect(message)
        else:
            self.pending.setdefault(stamp, {})[message.track_id] = message
            if len(self.pending) > 12:
                self.pending.popitem(last=False)

    def infer(self, image):
        frame = self.bridge.imgmsg_to_cv2(image, desired_encoding="bgr8")
        # A wider overhead stream includes the stop station. Keep YOLO's
        # original inspection image window and remap its boxes to the full frame.
        offset = max(0, (image.width - 640) // 2) if self.camera == "overhead" else 0
        if offset:
            frame = frame[:, offset:offset + 640]
        result = self.model.predict(frame, imgsz=640, conf=.25, device="cpu", verbose=False)[0]
        return [(self.model.names[int(label)], float(score),
                 [float(box[0]) + offset, float(box[1]), float(box[2]) + offset, float(box[3])])
                for label, score, box in zip(result.boxes.cls, result.boxes.conf, result.boxes.xyxy)]

    def process_wrist_frames(self):
        if len(self.frames) < 3:
            return
        # Let joint TF and overhead detection callbacks catch up with the image.
        stamp, image = self.frames.popitem(last=False)
        self.inspect_wrist(image, stamp)

    def inspect_wrist(self, image, stamp):
        if self.intrinsics is None or (self.wrist_stamp is not None
                                       and stamp - self.wrist_stamp < 150_000_000):
            return
        nearest = {}
        for (track_stamp, track_id), track in self.tracks.items():
            delta = abs(track_stamp - stamp)
            if delta <= 100_000_000 and (track_id not in nearest or delta < nearest[track_id][0]):
                nearest[track_id] = (delta, track)
        # Use the capture-time arm transform. A latest-TF projection can associate
        # a nearby carton with the wrong image when the wrist is moving.
        if not nearest:
            return
        try:
            transform = self.tf.lookup_transform("wrist_rgb_optical", "world",
                                                 Time.from_msg(image.header.stamp))
        except TransformException:
            return
        fx, fy, cx, cy = self.intrinsics
        visible = []
        for _, track in nearest.values():
            elapsed = (stamp - stamp_ns(track.header)) / 1e9
            point = Point(x=track.position.x + elapsed * track.velocity.x,
                          y=track.position.y + elapsed * track.velocity.y,
                          z=track.position.z)
            p = do_transform_point(PointStamped(header=track.header, point=point), transform).point
            if p.z <= .02:
                continue
            u, v = cx + fx*p.x/p.z, cy + fy*p.y/p.z
            if 0 <= u < image.width and 0 <= v < image.height:
                visible.append((track, u, v, .045*max(fx, fy)/p.z))
        if not visible:
            return
        self.wrist_stamp = stamp
        candidates = {track.track_id: [] for track, *_ in visible}
        for label, score, box in self.infer(image):
            left, top, right, bottom = box
            owners = [track.track_id for track, u, v, radius in visible
                      if math.hypot((left+right)/2-u, (top+bottom)/2-v) <= radius]
            if len(owners) == 1:
                candidates[owners[0]].append((label, score, box))
        for track, *_ in visible:
            self.publish_verdict(track, stamp, candidates[track.track_id])

    def inspect(self, track):
        if self.intrinsics is None:
            return
        stamp = stamp_ns(track.header)
        if stamp != self.last_stamp:
            self.boxes = self.infer(self.frames[stamp])
            self.last_stamp = stamp
        candidates = []
        for label, score, box in self.boxes:
            left, top, right, bottom = box
            center = ((left+right)/2, (top+bottom)/2)
            x, y = pixel_to_world(center, self.intrinsics, self.overhead_y)
            if math.hypot(x-track.position.x, y-track.position.y) <= .045:
                candidates.append((label, score, box))
        self.publish_verdict(track, stamp, candidates)

    def publish_verdict(self, track, stamp, candidates):
        # Prioritize a matching defect; a missing detection never grants permission.
        choice = max((item for item in candidates if item[0] != "normal"),
                     key=lambda item: item[1], default=None)
        if choice is None:
            choice = max((item for item in candidates if item[1] >= .70),
                         key=lambda item: item[1], default=None)
        verdict = "hold" if choice is None else "pass" if choice[0] == "normal" else "reject"
        self.results.publish(String(data=json.dumps({
            "stamp_ns": stamp, "track_id": track.track_id, "color": track.color,
            "verdict": verdict, "label": choice[0] if choice else None,
            "confidence": choice[1] if choice else None, "bbox": choice[2] if choice else None,
            "reason": ("matched_decision" if choice else
                       "normal_below_threshold" if candidates else "no_matching_detection"),
        })))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--weights", required=True)
    parser.add_argument("--camera", choices=("overhead", "wrist"), default="overhead")
    parser.add_argument("--overhead-y", type=float, default=0.90)
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = CartonQuality(args.weights, args.camera, args.overhead_y)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
