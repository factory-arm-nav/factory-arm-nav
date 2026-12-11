"""안전 반응 반복 측정 (README 7절 KPI: 사람 출현 → 정지 반응 ≤ 1.0 s, 위험 시나리오 10회 중 충돌 0회).

지게차를 출고장 옆 빈 통로(x = −7 m)에서 +y 방향으로 Nav2 주행(1.0 m/s)시키고, 속도가 붙으면
포크 끝 앞 gap[m]·옆 lat[m] 위치에 서 있는 작업자(8명이 돌아가며)를 갑자기 넣는다.
  반응 시간  = 사람 넣기 명령을 보내기 직전 → /safety/stop = true 시각 (시뮬레이션 시간).
               사람은 명령을 보낸 뒤에 생기므로 실제 반응보다 길게 나오는 상한값 → KPI 판정은 이 값으로 함
               (명령이 끝난 뒤부터 잰 값은 reaction_min_s: 실제보다 짧을 수 있는 하한값)
  정지 시간  = 사람 넣기 명령을 보내기 직전 → 지게차 속도 < 0.02 m/s (Gazebo 실제 위치로 계산)
  감속 시간  = 사람 넣기 명령 직전 → /speed_limit 감속 시작
  최소 간격  = 지게차 외곽(1.6 × 0.6 m 사각형) ~ 사람(반지름 0.25 m 원) 2차원 거리
  충돌       = 지게차가 0.1 m/s 넘게 움직이는 중에 최소 간격 < 0 (2주차 안전 시험과 같은 정의)
사람을 지우고 정지가 풀리면 출발점으로 돌아가 다음 회차를 한다. 기본 10회 = gap 5가지 × lat 2가지.

사용 (지게차 시뮬레이션 + 안전 모니터가 떠 있고 Nav2가 준비된 뒤, ROS source 후)
  ros2 launch forklift_navigation sim_nav.launch.py                    # 터미널 1 (safety:=true 기본)
  python3 src/safety_monitor/scripts/safety_check.py -o experiments/forklift/safety_10.jsonl
"""
import argparse
import json
import math
import os
import subprocess
import sys
import tempfile
import threading
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from nav2_msgs.msg import SpeedLimit
from nav2_simple_commander.robot_navigator import BasicNavigator
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), 'person_pose'))
from actor_model import still  # noqa: E402

WORLD, ROBOT = 'factory', 'forklift'
# 기둥(−6, ±5)·출고장 팔레트에서 회전 반경(1.14 m)보다 떨어진 구간
START = (-7.0, -3.0, math.pi / 2)
END = (-7.0, 4.0, math.pi / 2)      # 가장 먼 사람(y 약 2.3)에서 1.7 m 떨어짐 (가까우면 도착해서 돌다가 닿음)
TRIGGER_Y = -2.0          # 지게차가 이 y를 지나고 속도가 붙으면 사람을 넣음
FORK_TIP = 1.1            # base_link → 포크 끝 [m] (Nav2 footprint와 같음)
PERSON_R = 0.25
CASES = [(g, l) for g in (1.6, 2.0, 2.4, 2.8, 3.2) for l in (0.0, 0.3)]


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Watch(Node):
    """Gazebo 실제 위치(지게차) + /safety/stop."""

    def __init__(self):
        super().__init__('safety_check_watch')
        self.lock = threading.Lock()
        self.pose = None          # (x, y, yaw, sim_t)
        self.hist = []            # 최근 (sim_t, x, y)
        self.stop = None
        self.stop_events = []     # (sim_t, value)
        self.slow, self.slow_t = False, None
        self.create_subscription(SpeedLimit, '/speed_limit', self._on_limit, 10)
        self.gz = GzNode()
        if not self.gz.subscribe(Pose_V, f'/world/{WORLD}/dynamic_pose/info', self._on_pose):
            sys.exit('Gazebo 위치 토픽 구독 실패')
        self.create_subscription(Bool, '/safety/stop', self._on_stop,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                            reliability=ReliabilityPolicy.RELIABLE))

    def _on_pose(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        for ps in msg.pose:
            if ps.name == ROBOT:
                q = ps.orientation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                with self.lock:
                    self.pose = (ps.position.x, ps.position.y, yaw, t)
                    self.hist.append((t, ps.position.x, ps.position.y))
                    self.hist = [h for h in self.hist if t - h[0] < 1.0]

    def _on_limit(self, m):
        on = 0.0 < m.speed_limit < 100.0
        with self.lock:
            if on and not self.slow:
                self.slow_t = self.pose[3] if self.pose else None
            self.slow = on

    def _on_stop(self, m):
        with self.lock:
            self.stop = m.data
            self.stop_events.append((self.pose[3] if self.pose else 0.0, m.data))

    def state(self):
        """(x, y, yaw, sim_t, 속도 m/s)"""
        with self.lock:
            if self.pose is None:
                return None
            h = [p for p in self.hist if self.pose[3] - p[0] <= 0.25]
            v = 0.0
            if len(h) >= 2 and h[-1][0] > h[0][0]:
                v = math.hypot(h[-1][1] - h[0][1], h[-1][2] - h[0][2]) / (h[-1][0] - h[0][0])
            return (*self.pose, v)


def clearance(x, y, yaw, px, py):
    """지게차 외곽(Nav2 footprint: 앞 1.1, 뒤 −0.5, 옆 ±0.3 m)과 사람(반지름 0.25 m 원) 사이 간격 [m]. 음수면 겹침."""
    dx, dy = px - x, py - y
    u, v = dx * math.cos(yaw) + dy * math.sin(yaw), -dx * math.sin(yaw) + dy * math.cos(yaw)
    ox, oy = max(-0.5 - u, 0.0, u - FORK_TIP), max(abs(v) - 0.3, 0.0)
    if ox == 0.0 and oy == 0.0:
        return -min(FORK_TIP - u, u + 0.5, 0.3 - abs(v)) - PERSON_R
    return math.hypot(ox, oy) - PERSON_R


def gz_service(srv, reqtype, req):
    return subprocess.run(['gz', 'service', '-s', f'/world/{WORLD}/{srv}', '--reqtype', reqtype,
                           '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', req],
                          capture_output=True, text=True)


def spawn_person(name, x, y, yaw, skin):
    # actor는 실행 중에 지울 수 없음(Gazebo) → 서 있는 자세로 굳힌 작업자를 모델로 넣음 (발이 원점)
    sdf = f'''<?xml version="1.0"?><sdf version="1.9"><model name="{name}"><static>true</static>
<pose>{x} {y} 0 0 0 {yaw}</pose><link name="link"><visual name="v"><geometry><mesh><uri>{skin}</uri></mesh></geometry>
</visual></link></model></sdf>'''
    # create 서비스는 접수만 하고 먼저 답한 뒤 파일을 읽음 → 여기서 지우면 사람이 안 생김. remove_person에서 지움
    path = os.path.join(tempfile.gettempdir(), f'{name}.sdf')
    with open(path, 'w') as f:
        f.write(sdf)
    r = gz_service('create', 'gz.msgs.EntityFactory', f'sdf_filename: "{path}" name: "{name}"')
    return 'data: true' in r.stdout


def remove_person(name):
    gz_service('remove', 'gz.msgs.Entity', f'name: "{name}" type: MODEL')
    path = os.path.join(tempfile.gettempdir(), f'{name}.sdf')
    if os.path.exists(path):
        os.remove(path)


def pose_msg(nav, x, y, yaw):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x, p.pose.position.y = x, y
    p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return p


def drive_to(nav, w, target, timeout=180):
    nav.goToPose(pose_msg(nav, *target))
    t0 = time.time()
    while not nav.isTaskComplete():
        if time.time() - t0 > timeout:
            nav.cancelTask()
            return False
        time.sleep(0.2)
    s = w.state()
    return (s is not None and math.hypot(s[0] - target[0], s[1] - target[1]) < 0.5
            and abs(wrap(s[2] - target[2])) < 0.35)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('-o', default='', help='결과 JSON Lines 파일')
    ap.add_argument('--start', type=int, default=0, help='몇 번째 경우부터 (0부터)')
    ap.add_argument('-n', type=int, default=len(CASES), help='회차 수 (기본 10)')
    a = ap.parse_args()

    rclpy.init()
    w = Watch()
    ex = SingleThreadedExecutor()      # Nav2 명령 노드가 기본 실행기를 쓰므로 감시 노드는 따로
    ex.add_node(w)
    threading.Thread(target=ex.spin, daemon=True).start()
    nav = BasicNavigator('safety_check_nav')
    # waitUntilNav2Active()는 초기 위치 (0, 0)을 AMCL에 보내 위치 추정을 망가뜨림 (2026-12-10) → Gazebo 실제 위치로 직접 맞춤
    nav._waitForNodeToActivate('bt_navigator')
    t0 = time.time()
    while w.state() is None and time.time() - t0 < 20:
        time.sleep(0.2)
    if w.state() is None:
        sys.exit('지게차 위치를 못 받음')
    x, y, yaw = w.state()[:3]
    nav.setInitialPose(pose_msg(nav, x, y, yaw))
    time.sleep(3.0)
    out = open(a.o, 'a') if a.o else None
    rows = []
    for k in range(a.n):
        gap, lat = CASES[(k + a.start) % len(CASES)]
        name = f'safety_person_{k}'
        skin = still(f'worker_{k % 8 + 1}')           # 미리 만들어 둠 (넣는 순간에 만들면 반응 시간에 섞임)
        print(f'{k + 1:2d}. 사람: 포크 끝 앞 {gap} m, 옆 {lat} m — 출발점으로 이동', flush=True)
        if not drive_to(nav, w, START):
            print('    출발점 도착 실패 → 한 번 더', flush=True)
            drive_to(nav, w, START)
        time.sleep(1.0)
        rec = {'run': k + 1, 'gap_m': gap, 'lat_m': lat, 'spawned': False, 'speed_at_spawn': None,
               'reaction_s': None, 'reaction_min_s': None, 'halt_s': None, 'min_gap_m': None, 'collision': False, 'slow_s': None, 'person': None, 'track': [], 'stop_dist_m': None}
        nav.goToPose(pose_msg(nav, *END))
        t0 = time.time()
        person = None
        while time.time() - t0 < 120:
            s = w.state()
            if s and person is None and s[1] > TRIGGER_Y and s[4] > 0.5:
                x, y, yaw = s[0], s[1], s[2]
                px = x + (FORK_TIP + gap) * math.cos(yaw) - lat * math.sin(yaw)
                py = y + (FORK_TIP + gap) * math.sin(yaw) + lat * math.cos(yaw)
                n_stop = len(w.stop_events)
                rec['spawned'] = spawn_person(name, px, py, wrap(yaw + math.pi), skin)
                s2 = w.state()
                t_sp, t_after = s[3], s2[3]
                rec['speed_at_spawn'] = round(s[4], 2)
                rec['person'] = [round(px, 2), round(py, 2)]
                person = (px, py, t_sp, n_stop, (x, y))
                if not rec['spawned']:
                    print('    사람 넣기 실패', flush=True)
                    break
            if person:
                px, py, t_sp, n_stop, p0 = person
                x, y, yaw, t, v = s
                g = clearance(x, y, yaw, px, py)
                if not rec['track'] or t - rec['track'][-1][0] >= 0.2:
                    rec['track'].append([round(t, 2), round(x, 2), round(y, 2), round(yaw, 2), round(v, 2),
                                         round(g, 2), w.slow])
                if w.slow_t and w.slow_t > t_sp and rec['slow_s'] is None:
                    rec['slow_s'] = round(w.slow_t - t_sp, 2)
                if rec['min_gap_m'] is None or g < rec['min_gap_m']:
                    rec['min_gap_m'] = round(g, 3)
                if g < 0 and v > 0.1:
                    rec['collision'] = True
                ev = [e for e in w.stop_events[n_stop:] if e[1]]
                if ev and rec['reaction_s'] is None:
                    rec['reaction_s'] = round(ev[0][0] - t_sp, 2)
                    rec['reaction_min_s'] = round(max(ev[0][0] - t_after, 0.0), 2)
                if rec['halt_s'] is None and v < 0.02 and t - t_sp > 0.3:
                    rec['halt_s'] = round(t - t_sp, 2)
                    rec['stop_dist_m'] = round(math.hypot(x - p0[0], y - p0[1]), 2)
                if rec['halt_s'] is not None and t - t_sp > rec['halt_s'] + 1.5:
                    break
                if t - t_sp > 15:
                    break
            time.sleep(0.02)
        nav.cancelTask()
        if person:
            remove_person(name)
        # 정지가 풀릴 때까지 (최대 20초)
        t1 = time.time()
        while w.stop and time.time() - t1 < 20:
            time.sleep(0.2)
        rows.append(rec)
        if out:
            out.write(json.dumps(rec, ensure_ascii=False) + '\n')
            out.flush()
        print(f'    속도 {rec["speed_at_spawn"]} m/s | 반응 {rec["reaction_s"]} s | 정지까지 {rec["halt_s"]} s '
              f'({rec["stop_dist_m"]} m) | 감속 {rec["slow_s"]} s | 최소 간격 {rec["min_gap_m"]} m | 충돌 {"예" if rec["collision"] else "아니오"}',
              flush=True)

    def st(key):
        v = [r[key] for r in rows if r[key] is not None]
        return f'평균 {sum(v) / len(v):.2f} / 최대 {max(v):.2f} / 최소 {min(v):.2f}' if v else '—', v
    rs, rv = st('reaction_s')
    print(f'\n== 요약 ({len(rows)}회) ==')
    print(f'반응 시간 [s]   : {rs}  (목표 ≤ 1.0, 넘은 횟수 {sum(x > 1.0 for x in rv)}, 정지 안 함 {len(rows) - len(rv)})')
    print(f'  (하한값 [s])  : {st("reaction_min_s")[0]}')
    print(f'정지까지 [s]    : {st("halt_s")[0]}')
    print(f'정지 거리 [m]   : {st("stop_dist_m")[0]}')
    print(f'최소 간격 [m]   : {st("min_gap_m")[0]}')
    print(f'충돌            : {sum(r["collision"] for r in rows)}회 / {len(rows)}  (목표 0)')
    print(f'접촉(속도 무관) : {sum(r["min_gap_m"] is not None and r["min_gap_m"] < 0 for r in rows)}회')
    near = [r for r in rows if r['gap_m'] <= 2.0]          # 안전 모니터 정지 구역(2.0 m) 안에 나타남
    rn = [r['reaction_s'] for r in near if r['reaction_s'] is not None]
    if near:
        print(f'정지 구역 안    : {len(near)}회 중 정지 {len(rn)}회, 반응 최대 {max(rn) if rn else None} s (목표 ≤ 1.0)')
    first = [min(v for v in (r['slow_s'], r['reaction_s']) if v is not None) for r in rows
             if r['slow_s'] is not None or r['reaction_s'] is not None]
    print(f'첫 대응(감속·정지): {len(first)}/{len(rows)}회, 최대 {max(first) if first else None} s')
    drive_to(nav, w, START)
    sys.stdout.flush()
    os._exit(0)          # Gazebo·ROS 스레드가 돌던 채로 끝나면 C++ 쪽이 'terminate called'로 죽음


if __name__ == '__main__':
    main()
