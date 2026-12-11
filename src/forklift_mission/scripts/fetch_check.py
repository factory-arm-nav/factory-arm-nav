"""반출 미션 반복 측정 (README 7절 KPI: 반출 성공률 ≥ 90 %, 팔레트 앞 도착 오차 ≤ 10 cm / 5°).

FetchZone을 색을 돌아가며 N번 보내고, 오차를 모두 Gazebo 실제 위치로 잰다.
  ① 구역 앞 도착 (Nav2)  : ALIGN 단계가 시작될 때 지게차 자세 − pre_dock 자세 (위치 cm, 방향 °)
  ② 포크 정렬 (팔레트 앞) : LIFT 단계가 시작될 때 지게차 중심이 팔레트 중심선에서 옆으로 벗어난 거리(cm)와
                          진입 방향과의 각도(°)  ← KPI "팔레트 앞 도착 오차"
  ③ 내려놓기             : 반출한 팔레트의 최종 위치 − 출고장 칸 중심 (cm)
  + 걸린 시간(벽시계·시뮬레이션), 안전 일시 정지(PAUSED_SAFETY) 횟수, 실패 이유

출고장은 4칸뿐이라, 빈 칸이 없으면 놓인 팔레트를 방 밖(x = 30 m)으로 옮겨 비운다.
(지우면 반출 서버가 마지막 위치를 계속 기억해 칸이 찬 것으로 보임)
팔레트는 색마다 세대 0~3이라 같은 색은 3번까지 반출 가능 → 10회 = 파랑·빨강 3번, 초록·노랑 2번.

사용 (지게차 시뮬레이션이 떠 있고 Nav2가 준비된 뒤, ROS source 후)
  ros2 launch forklift_navigation sim_nav.launch.py            # 터미널 1
  python3 src/forklift_mission/scripts/fetch_check.py -n 10 -o experiments/forklift/fetch_10.jsonl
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
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from factory_interfaces.action import FetchZone
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from rclpy.action import ActionClient
from rclpy.node import Node

ORDER = ['BLUE', 'RED', 'GREEN', 'YELLOW']
NAME = {'BLUE': '파랑', 'RED': '빨강', 'GREEN': '초록', 'YELLOW': '노랑'}


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Poses:
    """Gazebo 실제 위치 (지게차·팔레트)."""

    def __init__(self, world, robot):
        self.robot = robot
        self.lock = threading.Lock()
        self.p = {}
        self.sim_t = 0.0
        self.gz = GzNode()
        if not self.gz.subscribe(Pose_V, f'/world/{world}/dynamic_pose/info', self._cb):
            sys.exit('Gazebo 위치 토픽 구독 실패')

    def _cb(self, msg):
        d = {}
        for ps in msg.pose:
            if ps.name == self.robot or ps.name.startswith('pallet_'):
                q = ps.orientation
                d[ps.name] = (ps.position.x, ps.position.y,
                              math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        with self.lock:
            self.p.update(d)
            self.sim_t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9

    def get(self, name):
        with self.lock:
            return self.p.get(name)

    def items(self):
        with self.lock:
            return dict(self.p)

    def now(self):
        with self.lock:
            return self.sim_t


def set_pose(world, name, x, y):
    req = f'name: "{name}" position {{ x: {x} y: {y} z: 0.0 }} orientation {{ w: 1.0 }}'
    subprocess.run(['gz', 'service', '-s', f'/world/{world}/set_pose', '--reqtype', 'gz.msgs.Pose',
                    '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', req], capture_output=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('-n', type=int, default=10, help='반출 횟수')
    ap.add_argument('-o', default='', help='결과 JSON Lines 파일')
    ap.add_argument('--colors', default='', help='색 순서 (예: BLUE,YELLOW). 비우면 파랑→빨강→초록→노랑 반복')
    ap.add_argument('--timeout', type=float, default=900.0, help='한 번의 반출 시간 한도 [s, 벽시계]')
    a = ap.parse_args()

    with open(os.path.join(get_package_share_directory('factory_gazebo'), 'config', 'zone_poses.yaml')) as f:
        zone = yaml.safe_load(f)
    world, robot = 'factory', 'forklift'
    slots = zone['outbound']['slots']
    colors = a.colors.split(',') if a.colors else [ORDER[i % 4] for i in range(a.n)]

    rclpy.init()
    node = Node('fetch_check')
    cli = ActionClient(node, FetchZone, '/forklift/fetch_zone')
    poses = Poses(world, robot)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    if not cli.wait_for_server(timeout_sec=60):
        sys.exit('반출 미션 서버(/forklift/fetch_zone)가 없음')
    t_wait = time.time()
    while poses.get(robot) is None and time.time() - t_wait < 20:
        time.sleep(0.2)

    out = open(a.o, 'a') if a.o else None
    cleared = 0
    rows = []
    for k, color in enumerate(colors, 1):
        cfg = zone['pallets'][color]
        c, pre = cfg['center'], cfg['pre_dock']
        # 출고장 빈 칸이 없으면 비움
        now = poses.items()
        taken = [n for n, (x, y, _) in now.items() if n.startswith('pallet_')
                 and any(math.hypot(x - s['x'], y - s['y']) < 0.35 for s in slots)]
        if len(taken) >= len(slots):
            for n in taken:
                set_pose(world, n, 30.0 + cleared * 1.5, 30.0)
                cleared += 1
            time.sleep(2.0)
            print(f'  (출고장 비움: {", ".join(taken)})', flush=True)
        # 반출할 팔레트 = 구역 중심에 가장 가까운 것
        cand = [(math.hypot(x - c['x'], y - c['y']), n) for n, (x, y, _) in poses.items().items()
                if n.startswith(f'pallet_{color.lower()}_')]
        pallet = min(cand)[1] if cand and min(cand)[0] < 0.15 else None

        rec = {'run': k, 'color': color, 'pallet': pallet, 'success': False, 'error': '',
               'nav_pos_cm': None, 'nav_yaw_deg': None, 'fork_lat_cm': None, 'fork_yaw_deg': None,
               'drop_cm': None, 'wall_s': None, 'sim_s': None, 'safety_pauses': 0}
        st = {'stage': ''}

        def on_fb(m, rec=rec, st=st, pallet=pallet, pre=pre):
            s = m.feedback.stage
            if s == st['stage']:
                return
            st['stage'] = s
            rp = poses.get(robot)
            if s == 'PAUSED_SAFETY':
                rec['safety_pauses'] += 1
            elif s == 'ALIGN' and rp and rec['nav_pos_cm'] is None:
                rec['nav_pos_cm'] = round(math.hypot(rp[0] - pre['x'], rp[1] - pre['y']) * 100, 1)
                rec['nav_yaw_deg'] = round(math.degrees(abs(wrap(rp[2] - pre['yaw']))), 1)
            elif s == 'LIFT' and rp and pallet and rec['fork_lat_cm'] is None:
                px, py, _ = poses.get(pallet)
                h = pre['yaw']   # 진입 방향
                lat = -math.sin(h) * (rp[0] - px) + math.cos(h) * (rp[1] - py)
                rec['fork_lat_cm'] = round(abs(lat) * 100, 2)
                rec['fork_yaw_deg'] = round(math.degrees(abs(wrap(rp[2] - h))), 2)

        t0, s0 = time.time(), poses.now()
        fut = cli.send_goal_async(FetchZone.Goal(color=color), feedback_callback=on_fb)
        while not fut.done() and time.time() - t0 < 30:
            time.sleep(0.1)
        gh = fut.result() if fut.done() else None
        if gh is None or not gh.accepted:
            rec['error'] = '목표 거절'
        else:
            rf = gh.get_result_async()
            while not rf.done() and time.time() - t0 < a.timeout:
                time.sleep(0.2)
            if not rf.done():
                gh.cancel_goal_async()
                rec['error'] = f'시간 초과 {a.timeout:.0f}초'
            else:
                r = rf.result()
                rec['success'] = r.status == GoalStatus.STATUS_SUCCEEDED and r.result.success
                rec['error'] = r.result.error
        rec['wall_s'] = round(time.time() - t0, 1)
        rec['sim_s'] = round(poses.now() - s0, 1)
        if pallet and poses.get(pallet):
            px, py, _ = poses.get(pallet)
            d = min(math.hypot(px - s['x'], py - s['y']) for s in slots)
            rec['drop_cm'] = round(d * 100, 1) if d < 0.5 else None
        rows.append(rec)
        if out:
            out.write(json.dumps(rec, ensure_ascii=False) + '\n')
            out.flush()
        print(f'{k:2d}. {NAME[color]} {"성공" if rec["success"] else "실패"} '
              f'{rec["wall_s"]:.0f}초(시뮬 {rec["sim_s"]:.0f}초) | 구역 앞 {rec["nav_pos_cm"]} cm {rec["nav_yaw_deg"]}° '
              f'| 포크 정렬 {rec["fork_lat_cm"]} cm {rec["fork_yaw_deg"]}° | 내려놓기 {rec["drop_cm"]} cm '
              f'| 안전정지 {rec["safety_pauses"]} {rec["error"]}', flush=True)
        time.sleep(2.0)

    # 요약
    def stat(key):
        v = [r[key] for r in rows if r[key] is not None]
        return (f'평균 {sum(v) / len(v):.1f} / 최대 {max(v):.1f}' if v else '—'), v
    ok = sum(r['success'] for r in rows)
    print(f'\n== 요약 ({len(rows)}회) ==')
    print(f'성공률            : {ok}/{len(rows)} = {100 * ok / max(len(rows), 1):.0f} %  (목표 ≥ 90 %)')
    lat_s, lat = stat('fork_lat_cm')
    yaw_s, yaw = stat('fork_yaw_deg')
    print(f'포크 정렬 옆 [cm] : {lat_s}  (목표 ≤ 10, 넘은 횟수 {sum(x > 10 for x in lat)})')
    print(f'포크 정렬 각 [°]  : {yaw_s}  (목표 ≤ 5, 넘은 횟수 {sum(x > 5 for x in yaw)})')
    print(f'구역 앞 위치 [cm] : {stat("nav_pos_cm")[0]}')
    print(f'구역 앞 방향 [°]  : {stat("nav_yaw_deg")[0]}')
    print(f'내려놓기 [cm]     : {stat("drop_cm")[0]}')
    print(f'걸린 시간 [s]     : {stat("wall_s")[0]}  (시뮬레이션 {stat("sim_s")[0]})')
    print(f'안전 일시 정지    : {sum(r["safety_pauses"] for r in rows)}회')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
