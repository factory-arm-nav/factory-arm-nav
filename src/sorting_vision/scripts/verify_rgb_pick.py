#!/usr/bin/env python3
"""Verify stopped picks requested by RGB detections on a four-carton Gazebo bench."""

import argparse
import copy
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import rclpy
from rclpy.action import ActionClient
from std_msgs.msg import Float64
from factory_interfaces.action import PickPlace
from factory_interfaces.msg import BoxDetection

from vacuum_pick import CARTON_SIZE, STACK_SLOT_INDICES
from verify_week1 import WeekOneCheck

COLORS = ('blue', 'red', 'green', 'yellow')
# The stop sensor's entry boundary is y=0.12 m. Use a fixed station
# coordinate slightly inside that boundary, allowing for stopping travel.
STATION_Y = 0.10


def make_world(source, output, colors):
    tree = ET.parse(source)
    parked = 0
    for model in tree.findall('world/model'):
        name = model.get('name')
        if not name.startswith('box_'):
            continue
        pose = model.find('pose')
        values = pose.text.split()
        if name.removeprefix('box_') in colors:
            index = colors.index(name.removeprefix('box_'))
            values[1] = str(0.90 + index * 1.60)
        else:
            # Retain model names and attachment plugins expected by the arm.
            # Park unused cartons away from the camera and working envelope.
            values[:2] = ['4.5', str(-1.0 + parked * 0.30)]
            parked += 1
        pose.text = ' '.join(values)
    with output.open('xb') as stream:
        tree.write(stream, encoding='utf-8', xml_declaration=True)


class RGBPickCheck(WeekOneCheck):
    def __init__(self):
        super().__init__()
        self.client = ActionClient(self, PickPlace, '/arm/pick_place')
        self.belt_speed = None
        self.tracks = {}
        self.create_subscription(BoxDetection, '/vision/detections', self.read_detection, 10)

    def read_belt(self, message: Float64):
        self.belt_speed = message.data
        super().read_belt(message)

    def read_detection(self, message):
        p = message.position
        # Retain whole top faces and reject the off-belt blue pallet.
        if (self.belt_speed is None or self.belt_speed <= 0 or message.header.frame_id != 'world'
                or not (0.55 <= p.x <= 0.95 and 0.49 <= p.y <= 1.25)
                or not all(math.isfinite(v) for v in (p.z, message.yaw))):
            return
        _, hits = self.tracks.get(message.track_id, (None, 0))
        self.tracks[message.track_id] = (message, hits + 1)

    def verify(self, colors, stream):
        if not self.client.wait_for_server(timeout_sec=75):
            raise RuntimeError('PickPlace action unavailable.')
        for color in colors:
            name = f'box_{color}'
            if not self.wait_until(lambda: self.stationary_at_pick(name), 70):
                raise RuntimeError(f'{color}: carton did not stop at the station.')
            candidates = [msg for msg, hits in self.tracks.values() if hits >= 3]
            if len(candidates) != 1:
                raise RuntimeError(f'{color}: expected one stable RGB track, found {len(candidates)}.')
            detection = candidates[0]
            if detection.color != color.upper():
                raise RuntimeError(f'{color}: RGB returned {detection.color}.')
            # Keep RGB x, z and yaw. Project downstream to the fixed stop
            # coordinate independently of the Gazebo reference pose.
            goal = PickPlace.Goal(color=detection.color, track_id=detection.track_id,
                                 pick_position=copy.copy(detection.position),
                                 stamp=detection.header.stamp, pick_yaw=detection.yaw,
                                 stop_and_pick=True, slot_index=STACK_SLOT_INDICES[0][0])
            goal.pick_position.y = STATION_Y
            actual = self.cartons[name]
            rgb = detection.position
            requested = (goal.pick_position.x, goal.pick_position.y, goal.pick_position.z)
            reference = (*actual[:2], actual[2] + CARTON_SIZE[2] / 2)
            entry = {
                'color': detection.color, 'track_id': detection.track_id,
                'rgb_stamp': [goal.stamp.sec, goal.stamp.nanosec],
                'rgb_top_xyz': [rgb.x, rgb.y, rgb.z], 'rgb_yaw_rad': goal.pick_yaw,
                'requested_top_xyz': requested, 'station_top_xyz': reference,
                'station_yaw_rad': actual[3], 'slot_index': goal.slot_index,
                'position_error_mm': math.dist(requested, reference) * 1000,
                'yaw_error_deg': abs(math.degrees(math.remainder(goal.pick_yaw - actual[3], math.pi))),
                'verified_on_pallet': False,
            }
            # The reference is only logged. It never fills or corrects the goal.
            self.tracks.clear()
            try:
                sent = self.client.send_goal_async(goal)
                if not self.wait_until(sent.done, 10) or not sent.result().accepted:
                    raise RuntimeError(f'{color}: PickPlace goal rejected or timed out.')
                result = sent.result().get_result_async()
                if not self.wait_until(result.done, 150):
                    raise RuntimeError(f'{color}: PickPlace result timed out.')
                response = result.result().result
                entry['action_success'] = response.success
                entry['action_error'] = response.error
                if not response.success:
                    raise RuntimeError(f'{color}: {response.error}')
                if not self.wait_until(lambda: self.on_pallet(name, color, 0, 0), 5):
                    raise RuntimeError(f'{color}: carton did not settle in its pallet slot.')
                entry['verified_on_pallet'] = True
                entry['placed_center_xyz'] = self.cartons[name][:3]
                self.get_logger().info(f'{color}: RGB track {goal.track_id} verified on pallet')
            finally:
                stream.write(json.dumps(entry) + '\n')
                stream.flush()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--make-world', nargs=2, type=Path, metavar=('SOURCE', 'OUTPUT'))
    selection = parser.add_mutually_exclusive_group()
    selection.add_argument('--count', type=int, choices=range(1, 5), default=4)
    selection.add_argument('--color', choices=COLORS, help='Isolate one color in a fresh bench')
    parser.add_argument('--report', type=Path)
    args = parser.parse_args()
    colors = (args.color,) if args.color else COLORS[:args.count]
    if args.make_world:
        make_world(*args.make_world, colors)
        return 0
    if args.report is None:
        parser.error('--report is required for an action trial')
    with args.report.open('x') as stream:
        rclpy.init()
        node = RGBPickCheck()
        try:
            node.verify(colors, stream)
        except RuntimeError as error:
            node.get_logger().error(str(error))
            return 1
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
