"""포크 정렬에 필요한 센서 정확도 재기: 팔레트 위치를 일부러 틀리게 알려 주고 포크를 넣어, 팔레트를 밀지 않는 한계를 찾는다.

반출 미션의 정렬은 Gazebo가 알려 주는 실제 위치를 쓴다 (DECISION D-116 단순화 1). 실물에서는 카메라·라이다로 팔레트를 재야 하므로,
그 센서가 얼마나 정확해야 하는지를 숫자로 답하려는 시험이다. 움직이는 코드는 반출 미션과 같은 함수(drive_line)를 쓴다.

  ./factory.sh start --forklift --no-gui
  python3 src/forklift_mission/scripts/fork_tolerance.py --ros-args -r /forklift/fetch_zone:=/fork_test/fetch_zone
결과 = 포크를 다 넣었을 때 팔레트가 밀린 거리·돌아간 각도 (성공: 1 cm·1° 안). 끝나면 시뮬레이션을 다시 켤 것 (지게차를 옮겨 놓아 AMCL이 틀어짐).
"""
import argparse
import json
import math
import os
import subprocess
import sys
import threading
import time

import rclpy
from forklift_mission.fetch_zone_server import FORK_CENTER_X, FORK_TIP_X, PALLET_HALF_LEN, Aborted, FetchZoneServer, wrap
from rclpy.executors import MultiThreadedExecutor

SIDE = [0, 5, 10, 15, 20, 25, 30, 40]            # 옆으로 틀린 거리 [mm], 양쪽 다
TURN = [1, 2, 3, 4, 6]                           # 방향으로 틀린 각도 [°], 양쪽 다
BOTH = [(10, 1), (10, 2), (15, 1), (15, 2)]      # 둘 다 틀림 (더 나쁜 쪽 부호끼리)


def set_pose(name, x, y, yaw, z=0.0):
    req = (f'name: "{name}" position {{x: {x} y: {y} z: {z}}} '
           f'orientation {{z: {math.sin(yaw / 2)} w: {math.cos(yaw / 2)}}}')
    r = subprocess.run(['gz', 'service', '-s', '/world/factory/set_pose', '--reqtype', 'gz.msgs.Pose', '--reptype',
                        'gz.msgs.Boolean', '--timeout', '5000', '--req', req], capture_output=True, text=True)
    return 'true' in r.stdout


class Goal:
    is_cancel_requested = False

    def publish_feedback(self, _):
        pass


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--only', choices=['all', 'side', 'turn'], default='all', help='side = 옆 오차만, turn = 방향·둘 다')
    a, _ = ap.parse_known_args()
    out = f'experiments/forklift/fork_tolerance_{a.only}.json'
    rclpy.init(args=sys.argv)
    n = FetchZoneServer()
    n.gh = Goal()
    ex = MultiThreadedExecutor()
    ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    time.sleep(4)
    color = 'RED'
    heading = n.zone['pallets'][color]['pre_dock']['yaw']
    pallet = n.pallet_in_zone(color)
    px, py, pyaw = n.pose(pallet)
    n.set_lift(0.0)
    stage = FORK_CENTER_X + PALLET_HALF_LEN + (FORK_TIP_X - FORK_CENTER_X) + n.p('staging_gap')
    side_t = [(s * k, 0) for s in SIDE for k in ((1, -1) if s else (1,))]
    turn_t = [(0, t * k) for t in TURN for k in (1, -1)] \
        + [(s * k, t * m) for s, t in BOTH for k, m in ((1, 1), (-1, 1))]
    trials = {'all': side_t + turn_t, 'side': side_t, 'turn': turn_t}[a.only]
    res = []
    for side, turn in trials:
        e, th = side / 1000, heading + math.radians(turn)
        hx, hy = math.cos(th), math.sin(th)
        bx, by = px - math.sin(heading) * e, py + math.cos(heading) * e         # 틀리게 알려 준 팔레트 중심
        set_pose(pallet, px, py, pyaw, 0.0)
        set_pose('forklift', bx - stage * hx, by - stage * hy, th, 0.02)
        time.sleep(1.5)
        p0 = n.pose(pallet)
        err = ''
        try:
            n.drive_line(bx - FORK_CENTER_X * hx, by - FORK_CENTER_X * hy, th, n.p('insert_speed'), '포크 넣기')
        except Aborted as ex_:
            err = str(ex_)
            n.stop()
        time.sleep(0.5)
        b = n.pose(pallet)
        r = dict(side_mm=side, turn_deg=turn, moved_mm=round(1000 * math.hypot(b[0] - p0[0], b[1] - p0[1]), 1),
                 turned_deg=round(abs(math.degrees(wrap(b[2] - p0[2]))), 2), error=err)
        r['ok'] = not err and r['moved_mm'] < 10 and r['turned_deg'] < 1.0
        res.append(r)
        print(f"옆 {side:+4d} mm, 방향 {turn:+3d}° → 팔레트 밀림 {r['moved_mm']:6.1f} mm, 돌아감 {r['turned_deg']:5.2f}° "
              f"{'성공' if r['ok'] else '실패'} {err}", flush=True)
        try:
            n.drive_line(bx - stage * hx, by - stage * hy, th, n.p('reverse_speed'), '후진')
        except Aborted:
            n.stop()
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, 'w') as f:
        json.dump(res, f, ensure_ascii=False, indent=1)
    print(f"== 성공 {sum(r['ok'] for r in res)}/{len(res)} → {out}")
    os._exit(0)


if __name__ == '__main__':
    main()
