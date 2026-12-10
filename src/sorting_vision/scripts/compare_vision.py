#!/usr/bin/env python3
"""Capture Gazebo ground truth and evaluate four-color carton detectors offline."""

import argparse
from collections import Counter, deque
import json
import math
from pathlib import Path
from statistics import mean
from time import monotonic, perf_counter

import cv2
import numpy as np
from scipy.optimize import linear_sum_assignment

COLORS = ('BLUE', 'RED', 'GREEN', 'YELLOW')
# The benchmark scores the central belt segment where the top face is visible.
SCORE_Y_MIN, SCORE_Y_MAX = 0.57, 1.23
BELT_X_MIN, BELT_X_MAX = 0.55, 0.95
MATCH_DISTANCE = 0.08


def capture(output, duration, interval):
    import rclpy
    from cv_bridge import CvBridge
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node as Gazebo
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image
    from std_msgs.msg import Float64

    output.mkdir(parents=True, exist_ok=False)
    rclpy.init()
    node = rclpy.create_node('d106_capture')
    bridge = CvBridge()
    gazebo = Gazebo()
    samples = deque(maxlen=40)
    intrinsics = None
    first = last = None
    saved = 0
    belt = node.create_publisher(Float64, '/conveyor/cmd_vel', 10)

    def poses(message):
        stamp = message.header.stamp.sec + message.header.stamp.nsec / 1e9
        cartons = []
        for pose in message.pose:
            if not pose.name.startswith('box_'):
                continue
            p, q = pose.position, pose.orientation
            yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
            cartons.append((pose.name, p.x, p.y, p.z, yaw))
        samples.append((stamp, cartons))

    def camera_info(message):
        nonlocal intrinsics
        intrinsics = (message.k[0], message.k[4], message.k[2], message.k[5])

    topic = '/world/sorting_bench/dynamic_pose/info'
    if not gazebo.subscribe(Pose_V, topic, poses):
        raise RuntimeError('Gazebo pose subscription failed.')
    with (output / 'frames.jsonl').open('w') as records:
        def image(message):
            nonlocal first, last, saved
            if not intrinsics or not samples or not belt.get_subscription_count():
                return
            stamp = message.header.stamp.sec + message.header.stamp.nanosec / 1e9
            if first is None:
                first = stamp
                belt.publish(Float64(data=0.10))
            if last is not None and stamp - last < interval - 1e-6:
                return
            # Gazebo poses and ROS images carry simulation timestamps.
            # Skip a frame if the nearest pose would move truth out of sync.
            pose_stamp, cartons = min(samples.copy(), key=lambda item: abs(item[0] - stamp))
            if abs(pose_stamp - stamp) > 0.04:
                return
            frame = bridge.imgmsg_to_cv2(message, desired_encoding='bgr8')
            height, width = frame.shape[:2]
            truth = []
            for name, x, y, z, yaw in cartons:
                if abs(z - 0.61) > 0.04:
                    continue
                corners = project_top(x, y, z, yaw, intrinsics, width, height)
                if corners:
                    truth.append({'name': name, 'color': name.split('_')[1].upper(),
                                  'x': x, 'y': y, 'yaw': yaw % math.pi, 'corners': corners})
            name = f'{saved:04d}.png'
            if not cv2.imwrite(str(output / name), frame):
                raise RuntimeError(f'Could not write {name}')
            records.write(json.dumps({'image': name, 'stamp': stamp, 'pose_stamp': pose_stamp,
                                      'intrinsics': intrinsics, 'truth': truth}) + '\n')
            last = stamp
            saved += 1

        node.create_subscription(CameraInfo, '/conveyor_cam/camera_info', camera_info, qos_profile_sensor_data)
        node.create_subscription(Image, '/conveyor_cam/image_raw', image, qos_profile_sensor_data)
        deadline = monotonic() + max(180, duration * 5)
        try:
            while monotonic() < deadline and (last is None or last - first < duration):
                rclpy.spin_once(node, timeout_sec=0.2)
        finally:
            belt.publish(Float64(data=0.0))
            gazebo.unsubscribe(topic)
            node.destroy_node()
            rclpy.try_shutdown()
    if last is None or last - first < duration:
        raise RuntimeError(f'Capture timed out after {saved} frames.')
    print(f'{output}: {saved} synchronized RGB frames', flush=True)


def project_top(x, y, z, yaw, intrinsics, width, height):
    fx, fy, cx, cy = intrinsics
    c, s = math.cos(yaw), math.sin(yaw)
    depth = 1.55 - (z + 0.06)
    # Rotate the four top-face corners using Gazebo yaw, then invert the
    # overhead camera's pixel-to-world mapping. Keep fully visible labels.
    corners = []
    for u, v in ((-0.10, -0.065), (0.10, -0.065), (0.10, 0.065), (-0.10, 0.065)):
        px = cx + (0.90 - (y + s*u + c*v)) * fx / depth
        py = cy + (0.75 - (x + c*u - s*v)) * fy / depth
        if not (0 <= px < width and 0 <= py < height):
            return None
        corners.append([px, py])
    return corners


def prepare(directory):
    for method in ('obb', 'hybrid'):
        dataset = (directory / method).resolve()
        for split in ('train', 'val', 'test', 'robust'):
            source = directory / split
            images = dataset / 'images' / split
            labels = dataset / 'labels' / split
            images.mkdir(parents=True, exist_ok=True)
            labels.mkdir(parents=True, exist_ok=True)
            for line in (source / 'frames.jsonl').open():
                row = json.loads(line)
                image = (source / row['image']).resolve()
                height, width = cv2.imread(str(image)).shape[:2]
                link = images / image.name
                if not link.exists():
                    link.symlink_to(image)
                output = []
                for obj in row['truth']:
                    corners = np.array(obj['corners']) / (width, height)
                    if method == 'obb':
                        # Ultralytics OBB uses normalized corners in order.
                        cls, coords = COLORS.index(obj['color']), corners.ravel()
                    else:
                        lo, hi = corners.min(axis=0), corners.max(axis=0)
                        cls, coords = 0, [*(lo + hi) / 2, *(hi - lo)]
                    output.append(f'{cls} ' + ' '.join(f'{v:.7f}' for v in coords))
                (labels / f'{image.stem}.txt').write_text('\n'.join(output) + ('\n' if output else ''))
        names = list(COLORS) if method == 'obb' else ['carton']
        (dataset / 'data.yaml').write_text(
            f'path: {dataset}\ntrain: images/train\nval: images/val\ntest: images/test\n'
            f'names: {json.dumps(names)}\n',
        )


def yolo_detections(model, method, frame, intrinsics, detect, image_size):
    from hsv_overhead_node import pixel_to_world

    result = model.predict(frame, imgsz=image_size, device='cpu', verbose=False, conf=0.25)[0]
    if method == 'obb':
        for corners, tag in zip(result.obb.xyxyxyxy.cpu().numpy(), result.obb.cls.cpu().numpy()):
            edges = np.roll(corners, -1, axis=0) - corners
            i = np.linalg.norm(edges, axis=1).argmax()
            x, y = pixel_to_world(corners.mean(axis=0), intrinsics)
            ax, ay = pixel_to_world(corners[i], intrinsics)
            bx, by = pixel_to_world(corners[(i + 1) % 4], intrinsics)
            yield {'color': COLORS[int(tag)], 'position': {'x': x, 'y': y},
                   'yaw': math.atan2(by - ay, bx - ax) % math.pi}
        return
    height, width = frame.shape[:2]
    for coords in result.boxes.xyxy.cpu().numpy():
        u1, v1, u2, v2 = np.rint(coords).astype(int)
        u1, v1, u2, v2 = max(0, u1), max(0, v1), min(width, u2), min(height, v2)
        if u1 >= u2 or v1 >= v2:
            continue
        fx, fy, cx, cy = intrinsics
        # Shift the principal point along with the crop so projection
        # returns the same world coordinates as processing the full image.
        candidates = list(detect(frame[v1:v2, u1:u2], (fx, fy, cx-u1, cy-v1)))
        if candidates:
            yield max(candidates, key=lambda item: cv2.contourArea(item[1]))[0]


def evaluate(directory, method, weights, image_size):
    from hsv_overhead_node import detect

    model = None
    if method in ('obb', 'hybrid'):
        from ultralytics import YOLO
        import torch

        torch.set_num_threads(1)
        model = YOLO(str(weights))

    def predict(frame, intrinsics):
        if model is not None:
            return list(yolo_detections(model, method, frame, intrinsics, detect, image_size))
        detections = [d for d, _ in detect(frame, intrinsics)]
        if method == 'hsv-belt':
            # Test the geometric filter offline before applying it to ROS output.
            return [d for d in detections if BELT_X_MIN <= d['position']['x'] <= BELT_X_MAX]
        return detections

    records = [json.loads(line) for line in (directory / 'frames.jsonl').read_text().splitlines()]
    if not records:
        raise ValueError(f'No captured frames in {directory}.')
    counts = Counter()
    colors = {color: Counter() for color in COLORS}
    confusion = {color: Counter() for color in COLORS}
    position_errors, yaw_errors, milliseconds = [], [], []
    cv2.setNumThreads(1)
    predict(cv2.imread(str(directory / records[0]['image'])), records[0]['intrinsics'])
    for row in records:
        frame = cv2.imread(str(directory / row['image']))
        start = perf_counter()
        detections = predict(frame, row['intrinsics'])
        milliseconds.append((perf_counter() - start) * 1e3)
        # Match all fully visible truth first, then score a central region.
        # This prevents an estimate just across a scoring boundary from
        # becoming a false miss for an otherwise correctly matched carton.
        truth = row['truth']
        scored = {i for i, obj in enumerate(truth) if SCORE_Y_MIN <= obj['y'] <= SCORE_Y_MAX}
        counts['truth'] += len(scored)
        for i in scored:
            colors[truth[i]['color']]['truth'] += 1
        used = set()
        if truth and detections:
            distances = np.array([[math.hypot(obj['x'] - d['position']['x'],
                                             obj['y'] - d['position']['y'])
                                   for d in detections] for obj in truth])
            # Match by geometry before scoring color. Wrong colors remain
            # visible as classification errors in the score.
            costs = np.where(distances <= MATCH_DISTANCE, distances, 1.0)
            for i, j in zip(*linear_sum_assignment(costs)):
                if distances[i, j] > MATCH_DISTANCE:
                    continue
                used.add(j)
                if i not in scored:
                    continue
                color = truth[i]['color']
                correct = color == detections[j]['color']
                counts['matched'] += 1
                counts['color_correct'] += correct
                colors[color]['matched'] += 1
                colors[color]['color_correct'] += correct
                confusion[color][detections[j]['color']] += 1
                position_errors.append(distances[i, j] * 1000)
                yaw_errors.append(abs(math.degrees(math.remainder(detections[j]['yaw'] - truth[i]['yaw'], math.pi))))
        for j, detection in enumerate(detections):
            point = detection['position']
            if j in used or not SCORE_Y_MIN <= point['y'] <= SCORE_Y_MAX:
                continue
            counts['unmatched'] += 1
            # Count belt-side distractors separately so a detector can
            # be compared both with and without a downstream belt filter.
            if not BELT_X_MIN <= point['x'] <= BELT_X_MAX:
                counts['off_belt_unmatched'] += 1
    result = {
        'frames': len(records), 'truth': counts['truth'], 'matched': counts['matched'],
        'missed': counts['truth'] - counts['matched'], 'unmatched_detections': counts['unmatched'],
        'off_belt_unmatched_detections': counts['off_belt_unmatched'],
        'correct_color': counts['color_correct'],
        'correct_color_pct_of_truth': round(100 * counts['color_correct'] / counts['truth'], 2) if counts['truth'] else None,
        'position_mean_mm': round(mean(position_errors), 2) if position_errors else None,
        'yaw_mean_deg': round(mean(yaw_errors), 2) if yaw_errors else None,
        'position_max_mm': round(max(position_errors), 2) if position_errors else None,
        'yaw_max_deg': round(max(yaw_errors), 2) if yaw_errors else None,
        'by_color': colors, 'color_confusion': confusion,
        'detector_mean_ms': round(mean(milliseconds), 3),
        'detector_fps': round(1000 / mean(milliseconds), 1),
    }
    if model is not None:
        result['yolo_image_size'] = image_size
    (directory / f'{method}_metrics.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('capture', 'prepare', 'hsv', 'hsv-belt', 'obb', 'hybrid'))
    parser.add_argument('directory', type=Path)
    parser.add_argument('--duration', type=float, default=96)
    parser.add_argument('--interval', type=float, default=0.9)
    parser.add_argument('--weights', type=Path)
    parser.add_argument('--imgsz', type=int, default=320, help='YOLO input size used in training')
    args = parser.parse_args()
    if args.mode == 'capture':
        if not (math.isfinite(args.duration) and math.isfinite(args.interval)
                and args.duration > 0 and args.interval > 0):
            parser.error('--duration and --interval must be positive finite seconds')
        capture(args.directory, args.duration, args.interval)
    elif args.mode == 'prepare':
        prepare(args.directory)
    else:
        if args.mode in ('obb', 'hybrid') and args.weights is None:
            parser.error('--weights is required for a YOLO evaluation')
        evaluate(args.directory, args.mode, args.weights, args.imgsz)


if __name__ == '__main__':
    main()
