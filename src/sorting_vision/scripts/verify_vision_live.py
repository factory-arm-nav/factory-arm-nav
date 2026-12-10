#!/usr/bin/env python3
"""Record live HSV ROS output and score it against Gazebo ground truth."""

import argparse
from bisect import bisect_left
from collections import Counter, defaultdict
import json
import math
from pathlib import Path
from statistics import mean
from time import monotonic

import numpy as np
from scipy.optimize import linear_sum_assignment

from compare_vision import MATCH_DISTANCE, SCORE_Y_MAX, SCORE_Y_MIN
from hsv_overhead_node import BELT_X_MAX, BELT_X_MIN, ETA_LINE_Y


def seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


def capture(path, duration):
    import rclpy
    from factory_interfaces.msg import BoxDetection
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node as Gazebo
    from std_msgs.msg import Float64, String

    rclpy.init()
    node = rclpy.create_node('sorting_vision_live_check')
    gazebo = Gazebo()
    belt = node.create_publisher(Float64, '/conveyor/cmd_vel', 10)
    frames, output, timing, truth = [], [], [], []
    topic = '/world/sorting_bench/dynamic_pose/info'

    def poses(message):
        stamp = message.header.stamp.sec + message.header.stamp.nsec / 1e9
        if truth and stamp - truth[-1][0] < 0.025:
            return
        cartons = {}
        for pose in message.pose:
            if pose.name.startswith('box_'):
                p, q = pose.position, pose.orientation
                yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
                cartons[pose.name] = [p.x, p.y, p.z, yaw]
        truth.append((stamp, cartons))

    def detection(msg):
        p = msg.position
        output.append({
            'stamp': seconds(msg.header.stamp), 'track': msg.track_id, 'color': msg.color,
            'x': p.x, 'y': p.y, 'yaw': msg.yaw, 'eta': seconds(msg.eta),
        })

    def processed_frame(msg):
        stamp = json.loads(msg.data)['stamp']
        frames.append(stamp['sec'] + stamp['nanosec'] / 1e9)

    if not gazebo.subscribe(Pose_V, topic, poses):
        raise RuntimeError('Could not subscribe to Gazebo pose data.')
    # Use the detector's lightweight per-frame output, including empty
    # frames, to avoid adding a second raw image consumer during timing.
    node.create_subscription(String, '/sorting_bench/detections', processed_frame, 30)
    node.create_subscription(BoxDetection, '/vision/detections', detection, 10)
    node.create_subscription(String, '/sorting_bench/vision_timing',
                             lambda msg: timing.append(json.loads(msg.data)), 10)
    deadline = monotonic() + max(45, duration * 4)
    start = None
    wall_start = None
    try:
        while rclpy.ok() and monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if (start is None and truth and frames and belt.get_subscription_count()
                    and node.count_publishers('/vision/detections')):
                start, wall_start = frames[-1], monotonic()
                belt.publish(Float64(data=0.10))
            if start is not None and frames[-1] - start >= duration:
                break
    finally:
        belt.publish(Float64(data=0.0))
        gazebo.unsubscribe(topic)
        node.destroy_node()
        rclpy.try_shutdown()
    if start is None or frames[-1] - start < duration:
        raise RuntimeError('Live capture did not finish. Check ROS and Gazebo discovery.')
    frames = [stamp for stamp in frames if stamp >= start]
    with path.open('x') as stream:
        json.dump({'frames': frames, 'detections': output, 'timing': timing,
                   'truth': truth, 'wall_seconds': monotonic() - wall_start}, stream)
    print(f'{path}: {len(frames)} frames, {len(output)} ROS detections', flush=True)


def score(raw):
    frames = sorted(set(raw['frames']))
    if len(frames) < 2:
        raise ValueError('At least two captured frames are required.')
    truth = raw['truth']
    if not truth:
        raise ValueError('Gazebo ground truth is missing.')
    stamps = [item[0] for item in truth]
    by_stamp = defaultdict(list)
    for row in raw['detections']:
        by_stamp[row['stamp']].append(row)
    position_errors, yaw_errors = [], []
    counts = Counter()
    per_carton = defaultdict(Counter)
    last_track = {}
    track_owner = {}
    switches = []
    forecasts = {}

    for stamp in frames:
        index = bisect_left(stamps, stamp)
        nearby = [i for i in (index - 1, index) if 0 <= i < len(stamps)]
        truth_stamp, cartons = min((truth[i] for i in nearby), key=lambda sample: abs(sample[0] - stamp))
        if abs(truth_stamp - stamp) > 0.04:
            counts['unsynchronized_frames'] += 1
            continue
        actual = [(name, p) for name, p in cartons.items()
                  if 0.54 <= p[0] <= 0.96 and 0.43 <= p[1] <= 1.37 and abs(p[2] - 0.61) < 0.04]
        targets = {i for i, (_, p) in enumerate(actual) if SCORE_Y_MIN <= p[1] <= SCORE_Y_MAX}
        observed = by_stamp[stamp]
        counts['off_belt'] += sum(not BELT_X_MIN <= d['x'] <= BELT_X_MAX for d in observed)
        for i in targets:
            counts['truth'] += 1
            per_carton[actual[i][0]]['truth'] += 1
        if targets and not observed:
            counts['frames_without_output'] += 1
        matched_detections = set()
        if actual and observed:
            distances = np.array([[math.hypot(p[0] - d['x'], p[1] - d['y']) for d in observed]
                                  for _, p in actual])
            # Associate by position so a color mistake remains visible in the score.
            costs = np.where(distances <= MATCH_DISTANCE, distances, 1.0)
            for i, j in zip(*linear_sum_assignment(costs)):
                if distances[i, j] > MATCH_DISTANCE:
                    continue
                matched_detections.add(j)
                if i not in targets:
                    continue
                name, p = actual[i]
                d = observed[j]
                counts['matched'] += 1
                counts['correct_color'] += d['color'] == name.split('_')[1].upper()
                per_carton[name]['matched'] += 1
                position_errors.append(float(distances[i, j]) * 1000)
                yaw_errors.append(abs(math.degrees(math.remainder(d['yaw'] - p[3], math.pi))))
                track = d['track']
                if name in last_track:
                    previous_track, previous_stamp = last_track[name]
                    if previous_track != track:
                        counts['id_switches'] += 1
                        switches.append({
                            'carton': name, 'old_track': previous_track, 'new_track': track,
                            'previous_stamp': previous_stamp, 'stamp': stamp,
                            'gap_seconds': round(stamp - previous_stamp, 3),
                            'intermediate_processed_frames': bisect_left(frames, stamp)
                            - bisect_left(frames, previous_stamp) - 1,
                        })
                if track in track_owner and track_owner[track] != name:
                    counts['id_reuses'] += 1
                last_track[name], track_owner[track] = (track, stamp), name
                # Apply a common 25 cm forecasting horizon and retain the
                # closest sample to it, including messages with a missing ETA.
                horizon_error = abs(d['y'] - (ETA_LINE_Y + 0.25))
                if horizon_error <= 0.035 and (name not in forecasts or horizon_error < forecasts[name][0]):
                    forecasts[name] = (horizon_error, d['eta'])
        counts['false_positive'] += sum(
            j not in matched_detections and SCORE_Y_MIN <= d['y'] <= SCORE_Y_MAX
            for j, d in enumerate(observed)
        )

    eta_errors = []
    for name, (_, eta) in forecasts.items():
        index = bisect_left(stamps, eta)
        if not eta or not 0 < index < len(stamps):
            continue
        t0, p0 = truth[index - 1]
        t1, p1 = truth[index]
        if name not in p0 or name not in p1:
            continue
        # Interpolate the actual y at the predicted time, rather than scoring
        # the nearest sensor sample at an arbitrary offset from that time.
        actual_y = p0[name][1] + (p1[name][1] - p0[name][1]) * (eta - t0) / (t1 - t0)
        eta_errors.append(abs(actual_y - ETA_LINE_Y) * 1000)

    first_ns, last_ns = round(frames[0] * 1e9), round(frames[-1] * 1e9)
    latency = [(v['publish_ns'] - v['capture_ns']) / 1e6 for v in raw['timing']
               if first_ns <= v['capture_ns'] <= last_ns]
    frame_output = len(set(frames) & by_stamp.keys())
    first_in_window, last_in_window = {}, {}
    for stamp, cartons in truth:
        if frames[0] <= stamp <= frames[-1]:
            for name in per_carton:
                if name in cartons:
                    first_in_window.setdefault(name, cartons[name][1])
                    last_in_window[name] = cartons[name][1]
    full_passes = sum(first_in_window[name] > SCORE_Y_MAX and last_in_window[name] < SCORE_Y_MIN
                      for name in first_in_window)
    scored_detections = counts['matched'] + counts['false_positive']
    return {
        'frames': len(frames), 'frames_with_detections': frame_output,
        'processed_sim_fps': round((len(frames) - 1) / (frames[-1] - frames[0]), 2),
        'processed_wall_fps': round(len(frames) / raw['wall_seconds'], 2),
        'detection_output_wall_fps': round(frame_output / raw['wall_seconds'], 2),
        'counts': {key: counts[key] for key in ('truth', 'matched', 'correct_color', 'false_positive',
                                               'frames_without_output', 'id_switches', 'id_reuses',
                                               'off_belt', 'unsynchronized_frames')},
        'correct_color_pct': round(100 * counts['correct_color'] / counts['truth'], 2) if counts['truth'] else None,
        'correct_detection_precision_pct': (round(100 * counts['correct_color'] / scored_detections, 2)
                                            if scored_detections else None),
        'cartons': len(per_carton), 'full_passes': full_passes,
        'missed': counts['truth'] - counts['matched'],
        'by_carton': dict(per_carton),
        'id_switch_events': switches,
        'position_mean_mm': round(mean(position_errors), 2) if position_errors else None,
        'position_max_mm': round(max(position_errors), 2) if position_errors else None,
        'yaw_mean_deg': round(mean(yaw_errors), 2) if yaw_errors else None,
        'yaw_max_deg': round(max(yaw_errors), 2) if yaw_errors else None,
        'eta_count': len(eta_errors), 'eta_missing': len(per_carton) - len(eta_errors),
        'eta_mean_mm': round(mean(eta_errors), 2) if eta_errors else None,
        'eta_max_mm': round(max(eta_errors), 2) if eta_errors else None,
        'eta_over_10_mm': sum(error > 10 for error in eta_errors),
        'latency_count': len(latency),
        'latency_mean_ms': round(mean(latency), 2) if latency else None,
        'latency_p95_ms': round(float(np.percentile(latency, 95)), 2) if latency else None,
        'latency_max_ms': max(latency, default=None),
        'latency_over_100_ms': sum(value > 100 for value in latency),
        'latency_negative': sum(value < 0 for value in latency),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('capture', 'score'))
    parser.add_argument('path', type=Path)
    parser.add_argument('--duration', type=float, default=110)
    args = parser.parse_args()
    if args.mode == 'capture':
        if not math.isfinite(args.duration) or args.duration <= 0:
            parser.error('--duration must be a positive finite number of seconds')
        if args.path.exists():
            parser.error(f'output already exists: {args.path}')
        capture(args.path, args.duration)
    else:
        print(json.dumps(score(json.loads(args.path.read_text())), indent=2))


if __name__ == '__main__':
    main()
