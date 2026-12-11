#!/usr/bin/env python3
"""Associate overhead or wrist YOLO results with Gazebo HSV carton tracks."""
import argparse
from collections import OrderedDict
from concurrent.futures import ThreadPoolExecutor
import json
import math
from time import monotonic_ns

import cv2
import numpy as np

from cv_bridge import CvBridge
from factory_interfaces.msg import BoxDetection
from geometry_msgs.msg import Point, PointStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import Bool, String
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformException, TransformListener
from rclpy.time import Time

from hsv_overhead_node import COLOR_RANGES, pixel_to_world

CLASSES = {"normal", "dent", "tear", "size_out_of_spec"}


def stamp_ns(header):
    return header.stamp.sec * 10**9 + header.stamp.nanosec


def carton_corner(image, track, intrinsics, camera_y):
    """Return whether the top outline is measurable and its missing corner box."""
    fx, fy, cx, cy = intrinsics
    depth = 1.55 - 0.67
    u = round(cx + (camera_y - track.position.y) * fx / depth)
    v = round(cy + (0.75 - track.position.x) * fy / depth)
    rx, ry = math.ceil(.15 * fx / depth), math.ceil(.15 * fy / depth)
    x0, y0 = u - rx, v - ry
    if x0 < 0 or y0 < 0 or u + rx >= image.shape[1] or v + ry >= image.shape[0]:
        return False, None
    hsv = cv2.cvtColor(image[y0:v + ry + 1, x0:u + rx + 1], cv2.COLOR_BGR2HSV)
    hue_mask = np.zeros(hsv.shape[:2], np.uint8)
    for lo, hi in COLOR_RANGES.get(track.color.upper(), ()):
        hue_mask |= cv2.inRange(hsv, (lo, 85, 45), (hi, 255, 255))
    values = hsv[:, :, 2][hue_mask != 0]
    if values.size < 800:
        return False, None
    # Retain the bright top surface and exclude darker, recessed panels.
    mask = hue_mask & cv2.inRange(hsv[:, :, 2], round(float(np.median(values)) * .76), 255)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    outline = max(contours, key=cv2.contourArea, default=None)
    if outline is None or cv2.contourArea(outline) < 800:
        return False, None
    if cv2.pointPolygonTest(outline, (float(rx), float(ry)), False) < 0:
        return False, None
    rect = cv2.minAreaRect(outline)
    corners = cv2.boxPoints(rect)
    length, width = sorted(rect[1], reverse=True)
    area = length * width
    if width == 0 or not 1.15 <= length / width <= 1.95:
        return False, None
    if np.any(corners < 2) or np.any(corners >= np.array(mask.shape[::-1]) - 2):
        return False, None
    hull = cv2.convexHull(outline)
    # A clipped corner leaves a pocket between the outline and its convex
    # hull. Compare those shapes so a slightly rotated box stays rectangular.
    filled = np.zeros_like(mask)
    convex = np.zeros_like(mask)
    cv2.drawContours(filled, [outline], -1, 255, cv2.FILLED)
    cv2.drawContours(convex, [hull], -1, 255, cv2.FILLED)
    pockets, _ = cv2.findContours(cv2.subtract(convex, filled), cv2.RETR_EXTERNAL,
                                  cv2.CHAIN_APPROX_SIMPLE)
    for pocket in sorted(pockets, key=cv2.contourArea, reverse=True):
        if cv2.contourArea(pocket) < .015 * area:
            break
        x, y, w, h = cv2.boundingRect(pocket)
        if min(math.hypot(x + w / 2 - px, y + h / 2 - py) for px, py in corners) <= .40 * width:
            return True, [x0 + x, y0 + y, x0 + x + w, y0 + y + h]
    return cv2.contourArea(outline) / area >= .93, None


class CartonQuality(Node):
    def __init__(self, weights, camera="overhead", overhead_y=0.90, *, paired_frames=False, diagnostics=False):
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
        self.diagnostics = diagnostics
        self.latest_job = None
        self.active_job = None
        self.last_inspected_stamp = None
        self.worker = ThreadPoolExecutor(max_workers=1) if camera == "overhead" else None
        if self.worker is not None:
            self.create_timer(.02, self.process_overhead_job)
        self.intrinsics = None
        prefix = "/wrist_cam" if camera == "wrist" else "/conveyor_cam"
        topic = "/vision/carton_quality_wrist" if camera == "wrist" else "/vision/carton_quality"
        self.results = self.create_publisher(String, topic, 10)
        if camera == "overhead":
            self.defect_preview = self.create_publisher(CompressedImage, "/vision/defect_preview", 1)
            self.defect_frames = OrderedDict()
            self.create_subscription(String, "/sort_manager/reject_event",
                                     self.show_confirmed_defect, 10)
        self.create_subscription(CameraInfo, f"{prefix}/camera_info", self.receive_info,
                                 qos_profile_sensor_data)
        use_pairs = camera == "overhead" and paired_frames
        self.create_subscription(
            Image, "/vision/inspection_image" if use_pairs else f"{prefix}/image_raw",
            self.receive_image, 4 if use_pairs else qos_profile_sensor_data,
        )
        self.create_subscription(BoxDetection, "/vision/detections", self.receive_track, 10)
        if use_pairs:
            # Pay the model's first-inference cost before a moving carton arrives.
            self.model.predict(np.zeros((480, 640, 3), dtype=np.uint8), imgsz=640,
                               conf=.25, device="cpu", verbose=False)
            self.ready = self.create_publisher(Bool, "/vision/carton_quality_ready", 10)
            self.create_timer(.25, self.publish_ready)

    def publish_ready(self):
        self.ready.publish(Bool(data=self.intrinsics is not None))

    def receive_info(self, message):
        if message.k[0] and message.k[4]:
            self.intrinsics = (message.k[0], message.k[4], message.k[2], message.k[5])

    def receive_image(self, image):
        stamp = stamp_ns(image.header)
        self.trace("image_received", stamp)
        self.frames[stamp] = image
        if len(self.frames) > 12:
            self.frames.popitem(last=False)
        if self.camera == "wrist":
            return
        for track in self.pending.pop(stamp, {}).values():
            self.queue_overhead(track)

    def receive_track(self, message):
        if message.header.frame_id != "world":
            return
        stamp = stamp_ns(message.header)
        self.trace("track_received", stamp, track_id=message.track_id)
        if self.camera == "wrist":
            self.tracks[stamp, message.track_id] = message
            if len(self.tracks) > 96:
                self.tracks.popitem(last=False)
            return
        if stamp in self.frames:
            self.queue_overhead(message)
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

    def trace(self, event, stamp, **details):
        if self.diagnostics:
            self.get_logger().info(json.dumps({
                "event": event, "capture_ns": stamp, "monotonic_ns": monotonic_ns(), **details,
            }))

    def queue_overhead(self, track):
        stamp = stamp_ns(track.header)
        if self.last_inspected_stamp is not None and stamp <= self.last_inspected_stamp:
            return
        if self.active_job is not None and stamp == self.active_job[0]:
            self.active_job[1][track.track_id] = track
            return
        # Keep one frame waiting behind the frame already running in YOLO.
        # Never combine detections with a different capture timestamp.
        if self.latest_job is None or stamp > self.latest_job[0]:
            if self.latest_job is not None:
                self.trace("superseded", self.latest_job[0], newer_capture_ns=stamp)
            self.latest_job = stamp, self.frames[stamp], {}
        if stamp == self.latest_job[0]:
            self.latest_job[2][track.track_id] = track
            self.trace("paired", stamp, track_id=track.track_id)

    def run_overhead_inference(self, image):
        started = monotonic_ns()
        boxes = self.infer(image)
        return boxes, started, monotonic_ns()

    def process_overhead_job(self):
        if self.active_job is not None:
            stamp, tracks, future, image = self.active_job
            if not future.done():
                return
            self.active_job = None
            self.last_inspected_stamp = stamp
            try:
                boxes, started, finished = future.result()
            except Exception as error:
                self.get_logger().error(f"Overhead YOLO inference failed: {error}")
            else:
                self.trace("inference_finished", stamp, started_ns=started, finished_ns=finished)
                frame = self.bridge.imgmsg_to_cv2(image, desired_encoding="bgr8")
                for track in tracks.values():
                    defects = self.inspect(track, boxes, frame)
                    for defect in defects:
                        key = (track.track_id, defect[0])
                        self.defect_frames[key] = (image, [item for item in defects if item[0] == defect[0]])
                        self.defect_frames.move_to_end(key)
                    while len(self.defect_frames) > 12:
                        self.defect_frames.popitem(last=False)
        if self.latest_job is not None and self.intrinsics is not None:
            stamp, image, tracks = self.latest_job
            self.latest_job = None
            if self.last_inspected_stamp is None or stamp > self.last_inspected_stamp:
                self.active_job = stamp, tracks, self.worker.submit(self.run_overhead_inference, image), image

    def inspect(self, track, boxes, frame):
        stamp = stamp_ns(track.header)
        candidates = []
        for label, score, box in boxes:
            left, top, right, bottom = box
            center = ((left+right)/2, (top+bottom)/2)
            x, y = pixel_to_world(center, self.intrinsics, self.overhead_y)
            if math.hypot(x-track.position.x, y-track.position.y) <= .045:
                candidates.append((label, score, box))
        regular, corner = carton_corner(frame, track, self.intrinsics, self.overhead_y)
        return self.publish_verdict(track, stamp, candidates, regular=regular, corner=corner)

    def show_confirmed_defect(self, message):
        try:
            event = json.loads(message.data)
            key = (int(event["track_id"]), event["label"])
        except (KeyError, TypeError, ValueError):
            return
        if event.get("stage") != "bypass":
            return
        # Display a red box only when the manager confirms that defect label
        # for this track. A single YOLO candidate can precede a normal verdict.
        if key[1] not in CLASSES - {"normal"}:
            return
        evidence = self.defect_frames.pop(key, None)
        if evidence is not None and self.defect_preview.get_subscription_count():
            image, defects = evidence
            self.publish_defect_preview(image, key[0], defects)

    def publish_defect_preview(self, image, track_id, defects):
        # Draw on the exact frame used for inference, even when the live view has moved on.
        frame = self.bridge.imgmsg_to_cv2(image, desired_encoding="bgr8").copy()
        # Magnify the defect with carton context. A corner pocket can be
        # only a few pixels wide after the full RGB frame is scaled in Qt.
        height, width = frame.shape[:2]
        left = min(round(box[0]) for _, _, box in defects)
        top = min(round(box[1]) for _, _, box in defects)
        right = max(round(box[2]) for _, _, box in defects)
        bottom = max(round(box[3]) for _, _, box in defects)
        pad = max(60, (right - left) // 2, (bottom - top) // 2)
        x0, y0 = max(0, left - pad), max(0, top - pad)
        crop = frame[y0:min(height, bottom + pad), x0:min(width, right + pad)]
        if not crop.size:
            return
        scale = 420 / crop.shape[1]
        preview = cv2.resize(crop, (420, max(1, round(crop.shape[0] * scale))),
                             interpolation=cv2.INTER_LINEAR)
        color = (0, 0, 255)
        for label, score, box in defects:
            x1, y1, x2, y2 = (round((value - offset) * scale)
                              for value, offset in zip(box, (x0, y0, x0, y0)))
            cv2.rectangle(preview, (x1, y1), (x2, y2), color, 3)
            evidence = f"{score:.1%}" if score is not None else "outline"
            text = f"#{track_id} {label} {evidence}"
            origin = (max(3, x1), max(19, y1 - 7))
            cv2.putText(preview, text, origin, cv2.FONT_HERSHEY_SIMPLEX, .48, (0, 0, 0), 4)
            cv2.putText(preview, text, origin, cv2.FONT_HERSHEY_SIMPLEX, .48, (255, 255, 255), 1)
        ok, encoded = cv2.imencode(".jpg", preview)
        if ok:
            self.defect_preview.publish(CompressedImage(
                header=image.header, format="jpeg", data=encoded.tobytes()))

    def publish_verdict(self, track, stamp, candidates, *, regular=False, corner=None):
        normal = max((item for item in candidates if item[0] == "normal" and item[1] >= .70),
                     key=lambda item: item[1], default=None)
        defects = []
        for item in candidates:
            if item[0] == "normal":
                continue
            if item[0] == "dent" and regular and corner is None and normal and item[1] < .45:
                continue
            if self.camera == "overhead" and item[0] == "dent" and item[1] < .35 and normal:
                # Only suppress weak dent predictions that cover the same area
                # as a strong normal prediction. Keep distinct defect boxes.
                left, top, right, bottom = item[2]
                x1, y1, x2, y2 = normal[2]
                width = max(0, min(right, x2) - max(left, x1))
                height = max(0, min(bottom, y2) - max(top, y1))
                overlap = width * height
                union = (right - left) * (bottom - top) + (x2 - x1) * (y2 - y1) - overlap
                if union > 0 and overlap / union >= .70:
                    self.trace("weak_dent_suppressed", stamp, track_id=track.track_id,
                               dent_score=item[1], normal_score=normal[1])
                    continue
            defects.append(item)
        # Use the localized corner pocket as evidence even when YOLO passes
        # the carton. The manager still requires consecutive matching frames.
        model_defect = max(defects, key=lambda item: item[1], default=None)
        geometry_defect = ("dent", None, corner) if corner is not None else None
        if geometry_defect is not None:
            # The model can box the whole carton. Use the measured pocket
            # for the dent overlay when a localized outline is available.
            defects = [item for item in defects if item[0] != "dent"] + [geometry_defect]
        choice = model_defect or geometry_defect or normal
        if geometry_defect is not None and choice[0] == "dent":
            choice = geometry_defect
        verdict = "hold" if choice is None else "pass" if choice[0] == "normal" else "reject"
        self.trace("published", stamp, track_id=track.track_id, verdict=verdict,
                   position_y=track.position.y, label=choice[0] if choice else None,
                   confidence=choice[1] if choice else None)
        self.results.publish(String(data=json.dumps({
            "stamp_ns": stamp, "track_id": track.track_id, "color": track.color,
            "position_y": track.position.y,
            "verdict": verdict, "label": choice[0] if choice else None,
            "confidence": choice[1] if choice else None, "bbox": choice[2] if choice else None,
            "source": "outline" if choice is geometry_defect and choice is not None else "yolo",
            "reason": ("matched_decision" if choice else
                       "normal_below_threshold" if candidates else "no_matching_detection"),
        })))
        # The manager receives one verdict, while the operator sees every retained defect box.
        return defects


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--weights", required=True)
    parser.add_argument("--camera", choices=("overhead", "wrist"), default="overhead")
    parser.add_argument("--overhead-y", type=float, default=0.90)
    parser.add_argument("--paired-frames", action="store_true")
    parser.add_argument("--timing-diagnostics", action="store_true")
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = CartonQuality(args.weights, args.camera, args.overhead_y,
                         paired_frames=args.paired_frames, diagnostics=args.timing_diagnostics)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node.worker is not None:
            node.worker.shutdown(cancel_futures=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
