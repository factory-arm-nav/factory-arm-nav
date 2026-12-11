"""사람이 없는 사진 모으기: 기둥·팔레트 틈을 사람으로 잘못 보지 않게 배우는 데 쓴다.

지게차를 팔레트 접근 길·출고장 길·통로에 옮겨 가며 카메라 사진만 저장한다. 4장 중 1장은 시험용(test)으로 따로 둔다.
  ./factory.sh start --no-gui              # 또는 --forklift (사람 없이)
  python3 src/safety_monitor/scripts/person_pose/empty_scenes.py --name full --count 240
  python3 src/safety_monitor/scripts/person_pose/empty_scenes.py --name outbound --count 320 --seed 3 --outbound
끝나면 시뮬레이션을 다시 켤 것 (지게차를 옮겨 놓아 AMCL이 틀어짐).
"""
import argparse
import math
import os
import random
import subprocess
import threading
import time

import cv2
import rclpy
import yaml
from cv_bridge import CvBridge
from outbound_pallets import OutboundPallets
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

WS = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), *['..'] * 4))
OUT = os.path.join(WS, 'experiments', 'forklift', 'person_pose', 'empty')


def set_pose(x, y, yaw):
    req = f'name: "forklift" position {{x: {x} y: {y} z: 0.02}} orientation {{z: {math.sin(yaw / 2)} w: {math.cos(yaw / 2)}}}'
    subprocess.run(['gz', 'service', '-s', '/world/factory/set_pose', '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                    '--timeout', '5000', '--req', req], capture_output=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--name', default='forklift', help='사진 이름 앞에 붙임')
    ap.add_argument('--count', type=int, default=240)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--outbound', action='store_true', help='출고장에 팔레트를 채워 가며 출고장·분류 셀을 멀리서 봄')
    a = ap.parse_args()
    rng = random.Random(a.seed)
    with open(os.path.join(WS, 'src', 'factory_gazebo', 'config', 'zone_poses.yaml')) as f:
        z = yaml.safe_load(f)
    rclpy.init()
    n, last, br = Node('empty_scenes'), [None], CvBridge()
    n.create_subscription(Image, '/forklift/camera/image_raw', lambda m: last.__setitem__(0, m), qos_profile_sensor_data)
    ex = SingleThreadedExecutor()
    ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    while last[0] is None:
        time.sleep(0.2)
    for s in ('train', 'test'):
        os.makedirs(os.path.join(OUT, s), exist_ok=True)
    show = OutboundPallets(rng) if a.outbound else None
    for i in range(a.count):
        if show:
            if i % 4 == 0:
                show.shuffle()
            x, y = rng.choice([(-6.3, 0), (-5.5, 2), (-5.5, -2), (-7, 3.4), (-7, -3.4), (-8, -4), (-3, 3.6), (-3, -3.6), (-2.2, 0.3), (-1.5, 4.3), (-1.5, -4.3)])
            x, y = x + rng.uniform(-.4, .4), y + rng.uniform(-.4, .4)
            tx, ty = (-8.3, rng.uniform(-1.5, 1.5)) if rng.random() < 0.7 else (0.3, 0.0)       # 출고장 / 로봇팔 쪽
            yaw = math.atan2(ty - y, tx - x) + rng.uniform(-0.8, 0.8)
        elif rng.random() < 0.75:                                   # 팔레트 접근 길 (가장 자주 서는 곳)
            v = z['pallets'][rng.choice(list(z['pallets']))]
            h, d = v['pre_dock']['yaw'], rng.uniform(0.9, 3.4)
            side = rng.gauss(0, 0.12)
            x = v['center']['x'] - d * math.cos(h) - side * math.sin(h)
            y = v['center']['y'] - d * math.sin(h) + side * math.cos(h)
            yaw = h + math.radians(rng.gauss(0, 12))
        else:                                                     # 통로·출고장 길
            x, y = rng.choice([(-5.5, 0), (-7, -3), (-7, 0), (-7, 3), (-3.5, 3.6), (-3.5, -3.6), (-8, -4), (-6.6, 1.0)])
            x, y, yaw = x + rng.uniform(-.3, .3), y + rng.uniform(-.3, .3), rng.uniform(-math.pi, math.pi)
        set_pose(x, y, yaw)
        time.sleep(0.35)
        cv2.imwrite(os.path.join(OUT, 'test' if i % 4 == 3 else 'train', f'{a.name}_{i:04d}.jpg'),
                    br.imgmsg_to_cv2(last[0], 'bgr8'), [cv2.IMWRITE_JPEG_QUALITY, 95])
    print(f'사진 {a.count}장 → {OUT}', flush=True)
    os._exit(0)


if __name__ == '__main__':
    main()
