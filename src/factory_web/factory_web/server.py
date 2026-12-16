"""웹 관제 화면: ROS 노드 하나가 웹 서버도 겸한다. 브라우저로 http://localhost:8080

  ROS (백그라운드 스레드)                         브라우저
  /inventory · /safety/alert · /e_stop ─┐
  /sort_manager/fetch_status · 지도 · TF ─┼─▶ 상태 JSON ──(SSE, 5 Hz)──▶ /events
  /safety/pose_image · /vision/debug_image ┴─▶ JPEG ──────────────────▶ /cam/pose.jpg, /cam/vision.jpg
                                    ◀── POST /api/... (분류 시작·정지, 반출, 취소, 비상정지, 에이전트 질문)

왜 이렇게 하나
- 추가 설치(apt·pip)가 없다: Python 표준 http.server + 이미 있는 rclpy·cv_bridge·OpenCV만 쓴다.
- 기존 두 GUI(PySide6)와 같은 토픽·서비스를 쓴다. 기능은 같고 화면만 브라우저로 옮긴 것.
- use_sim_time을 켜지 않는다 (/clock 690 Hz를 Python이 받으면 CPU 한 코어를 씀, ros_qt_bridge.py 참고).
- 지게차를 움직이는 명령은 모두 분류 관리자를 거친다(관제 GUI와 같음, 2026-12-10 통합 결과).
  에이전트는 반출을 '제안'만 하고, 화면에서 사람이 [승인]해야 실행한다 (D-124).

실행: ros2 run factory_web factory_web          (포트를 바꾸려면 --ros-args -p port:=8090)
"""
import json
import math
import os
import re
import signal
import subprocess
import threading
import time
import traceback
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import rclpy
import yaml
from action_msgs.srv import CancelGoal
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from factory_interfaces.msg import Interlock, Inventory, SafetyAlert
from factory_interfaces.srv import AskAgent, StartSorting
from geometry_msgs.msg import PoseArray, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Bool, Empty, Float64, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

COLORS = ['BLUE', 'RED', 'GREEN', 'YELLOW']          # Inventory·Interlock 배열 순서
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class WebBridge(Node):
    """ROS 쪽: 받은 것을 self.state에 모아 두고, 웹 요청이 오면 서비스를 부른다."""

    def __init__(self):
        super().__init__('factory_web')
        self.declare_parameter('port', 8080)
        self.declare_parameter('image_rate', 60.0)       # [Hz] 카메라 JPEG를 이보다 자주 만들지 않음
        self.lock = threading.Lock()
        self.img_cond = threading.Condition()
        self.img_seq = {}
        self.br = CvBridge()
        self.state = dict(inventory=None, fetch=None, interlock=None, e_stop=False, robot=None, path=[],
                          people=[], fall=None, scan=[], t_scan=0.0, alerts=[], reports=[], hotspots=[], carton=None, weights=None, map=None, t_inventory=0.0,
                          t_robot=0.0, speed=0.0, fetch_log=[], fetch_hist=[], alert_count=[0, 0, 0],
                          defect=None, started=time.time(), epoch=0, sim=dict(phase='idle', message='', t=0.0))
        self.fetch_job = None                            # 반출 단계 기록을 새로 시작할 때 판단
        self.map_png = None
        self.jpeg = {}                                   # 'pose' | 'vision' | 'cell' | 'factory' → (bytes, 받은 시각)
        self.snaps = {}                                  # 경보 순간 전방 카메라 스냅샷 (최근 40장)
        self.snap_order = []
        self.snap_seq = 0
        self.last_img_t = {}

        zp = os.path.join(get_package_share_directory('factory_gazebo'), 'config', 'zone_poses.yaml')
        with open(zp) as f:
            z = yaml.safe_load(f)
        self.layout = dict(
            pallets={c: dict(x=p['center']['x'], y=p['center']['y'], yaw=p['center']['yaw'], aisle=p.get('aisle'))
                     for c, p in z['pallets'].items()},
            outbound=z['outbound']['slots'], standby=z['standby'], walkways=z.get('walkways', {}),
            landmarks=z.get('landmarks', {}),
            # 분류 셀 장비 (factory_gazebo/worlds/factory.sdf.xacro의 자리 표시와 같은 값). 라이다 지도에는 점으로만 보여서 그림으로 덧그림
            cell=dict(conveyor=dict(x=0.85, y=0.5, sx=0.5, sy=4.0), reject=dict(x=0.85, y=-1.78, sx=0.45, sy=0.35),
                      arm=dict(x=0.0, y=0.0, r=0.25), feed_y=2.5))

        n = self
        n.create_subscription(Inventory, '/inventory', self.on_inventory, 10)
        n.create_subscription(String, '/sort_manager/fetch_status', self.on_fetch, LATCHED)
        n.create_subscription(String, '/forklift/agent/report', self.on_report,
                              QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        n.create_subscription(String, '/sort_manager/current_carton', lambda m: self.put('carton', self.loads(m.data)), LATCHED)
        n.create_subscription(String, '/sort_manager/pallet_weights', lambda m: self.put('weights', self.loads(m.data)), LATCHED)
        n.create_subscription(Interlock, '/forklift/interlock', self.on_interlock, LATCHED)
        n.create_subscription(SafetyAlert, '/safety/alert', self.on_alert, 10)
        n.create_subscription(Bool, '/e_stop', lambda m: self.put('e_stop', bool(m.data)), LATCHED)
        n.create_subscription(OccupancyGrid, '/map', self.on_map, LATCHED)
        n.create_subscription(Path, '/plan', self.on_path, 10)
        n.create_subscription(PoseArray, '/people/poses', self.on_people, 10)
        self.sim_t = 0.0                                 # 마지막 라이다의 시뮬레이션 시각
        self.scan_msg = None                             # 최신 라이다 (자기 몸·실은 팔레트를 지운 것)
        n.create_subscription(LaserScan, '/scan_filtered', lambda m: setattr(self, 'scan_msg', m), qos_profile_sensor_data)
        n.create_subscription(Image, '/safety/pose_image', lambda m: self.on_image('pose', m), qos_profile_sensor_data)
        n.create_subscription(Image, '/vision/debug_image', self.on_vision_fallback, qos_profile_sensor_data)
        n.create_subscription(Image, '/vision/defect_debug', self.on_defect_debug, qos_profile_sensor_data)
        n.create_subscription(String, '/sort_manager/reject_event', self.on_reject_event, 10)
        n.create_subscription(Image, '/cell_cam/image_raw', lambda m: self.on_image('cell', m), qos_profile_sensor_data)
        n.create_subscription(Image, '/factory_cam/image_raw', lambda m: self.on_image('factory', m), qos_profile_sensor_data)

        self.estop_pub = n.create_publisher(Bool, '/e_stop', LATCHED)
        self.surprise_pub = n.create_publisher(Empty, '/people/surprise', 10)
        self.fall_pub = n.create_publisher(String, '/people/fall', 10)
        n.create_subscription(String, '/people/event', self.on_people_event, 10)
        self.init_pub = n.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.restart_proc = None                         # 시뮬 다시 시작 중인 factory.sh
        self.fallen_active = False
        self.fallen_timer = None
        self.defect_seq = 0
        self.last_defect_cam_t = 0.0
        self.tf_stamp = None                             # 마지막 TF 시각 = 시뮬레이션 시각 (/clock을 받지 않으므로)
        self.cli_start = n.create_client(StartSorting, '/sort_manager/start')
        self.cli_stop = n.create_client(Trigger, '/sort_manager/stop')
        self.cli_fetch = {c: n.create_client(Trigger, f'/sort_manager/fetch_{c.lower()}') for c in COLORS}
        self.cli_cancel = n.create_client(CancelGoal, '/sort_manager/cancel_fetch')
        self.cli_agent = n.create_client(AskAgent, '/forklift/agent/ask')

        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.create_timer(0.1, self.poll_robot)
        self.create_timer(0.2, self.poll_scan)
        self.create_timer(1.0, self.poll_restart)
        share = get_package_share_directory('factory_web')
        self.factory_sh = os.path.realpath(os.path.join(share, '..', '..', '..', '..', 'factory.sh'))
        zp = os.path.join(get_package_share_directory('factory_gazebo'), 'config', 'zone_poses.yaml')
        with open(zp) as f:
            self.standby = yaml.safe_load(f)['standby']

    # ------------------------------------------------------------------ 받기
    @staticmethod
    def loads(text):
        try:
            return json.loads(text)
        except ValueError:
            return text

    def put(self, key, value):
        with self.lock:
            self.state[key] = value

    def on_inventory(self, m):
        inv = dict(counts=[int(v) for v in m.counts], reserved=[bool(v) for v in m.reserved],
                   pallet_present=[bool(v) for v in m.pallet_present], outbound_free=int(m.outbound_free),
                   unsorted=int(m.unsorted), conveyor_stops=int(m.conveyor_stops), sort_state=m.sort_state,
                   processed=int(m.processed), target=int(m.target))
        with self.lock:
            self.state['inventory'] = inv
            self.state['t_inventory'] = time.time()

    def on_fetch(self, m):
        """반출 단계가 바뀐 시각을 서버가 기록 → 화면을 새로 열어도 단계별 시간이 남음."""
        f = self.loads(m.data)
        if not isinstance(f, dict):
            return
        now = time.time()
        with self.lock:
            self.state['fetch'] = f
            log = self.state['fetch_log']
            if f.get('job') != self.fetch_job:
                self.fetch_job = f.get('job')
                log = self.state['fetch_log'] = []
            stage = f.get('stage')
            if not log or log[-1]['stage'] != stage:
                log.append(dict(stage=stage, t=now))
                if stage in ('DONE', 'FAILED', 'CANCELED'):
                    self.state['fetch_hist'] = (self.state['fetch_hist'] + [dict(
                        color=f.get('color'), result=stage, sec=round(now - log[0]['t'], 1), t=now)])[-20:]

    def on_interlock(self, m):
        self.put('interlock', dict(blocked=[bool(v) for v in m.blocked], gap=[round(float(g), 2) for g in m.gap], pose_ok=bool(m.pose_ok),
                                   reason=m.reason))

    def save_snap(self, *cams):
        """cams 중 먼저 있는 카메라의 최신 사진을 보관하고 번호를 돌려줌 (최근 40장, 사진이 없으면 None)."""
        item = next((self.jpeg[c] for c in cams if c in self.jpeg), None)
        if item is None:
            return None
        with self.lock:
            self.snap_seq += 1
            sid = str(self.snap_seq)
            self.snaps[sid] = item[0]
            self.snap_order.append(sid)
            while len(self.snap_order) > 40:
                self.snaps.pop(self.snap_order.pop(0), None)
        return sid

    def on_alert(self, m):
        now = time.time()
        snap_id = None
        if int(m.level) >= 1:
            snap_id = self.save_snap('cell' if m.type == 'CELL_INTRUSION' else 'pose', 'pose')
        a = dict(t=now, level=int(m.level), type=m.type, distance=round(float(m.distance), 2),
                 message=m.message, snap=snap_id)
        with self.lock:
            self.state['alerts'] = ([a] + self.state['alerts'])[:60]
            if a['level'] <= 2:
                self.state['alert_count'][a['level']] += 1
            if a['level'] >= 1:
                pos = (0.0, 0.0) if m.type == 'CELL_INTRUSION' else (self.state['robot'][:2] if self.state['robot'] else None)
                if pos is not None:
                    self.state['hotspots'] = (self.state['hotspots'] + [(round(pos[0], 2), round(pos[1], 2), a['level'])])[-300:]

    def on_report(self, m):
        d = self.loads(m.data)
        if not isinstance(d, dict) or not d.get('report'):
            return
        key = f"{d.get('incident_id')}:{d.get('time')}"
        with self.lock:
            reps = self.state['reports']
            if any(f"{r.get('incident_id')}:{r.get('time')}" == key for r in reps):
                return
            self.state['reports'] = (reps + [d])[-10:]

    def on_map(self, m):
        w, h = m.info.width, m.info.height
        g = np.array(m.data, dtype=np.int16).reshape(h, w)
        # 라이다로 만든 지도는 점이 흩어져 보기 어려움 → 도면처럼 다시 그림
        #   모름 = 투명, 바닥 = 어두운 남색, 벽 = 밝은 선. 작은 점(물건·잡음 5칸 미만)은 지우고 3배로 키워 부드럽게
        known = g >= 0
        wall = (g >= 50).astype(np.uint8)
        n_lab, lab, stats, _ = cv2.connectedComponentsWithStats(wall, connectivity=8)
        keep = np.zeros(n_lab, bool)
        keep[1:] = stats[1:, cv2.CC_STAT_AREA] >= 5
        wall = keep[lab].astype(np.uint8)
        rows, cols = np.nonzero(known)                   # 아는 칸만 남기고 잘라 화면에 크게 (여유 4칸)
        r0, c0 = (max(0, rows.min() - 4), max(0, cols.min() - 4)) if len(rows) else (0, 0)
        r1, c1 = (min(h, rows.max() + 5), min(w, cols.max() + 5)) if len(rows) else (h, w)
        known, wall = np.flipud(known[r0:r1, c0:c1]), np.flipud(wall[r0:r1, c0:c1])   # 행 0 = 지도 위쪽 (y 최대)
        k = 3
        big = lambda a: cv2.resize(a.astype(np.float32), None, fx=k, fy=k, interpolation=cv2.INTER_NEAREST)  # noqa: E731
        floor_a = cv2.GaussianBlur(big(known), (3, 3), 0)
        wall_a = cv2.GaussianBlur(big(cv2.dilate(wall, np.ones((2, 2), np.uint8))), (3, 3), 0)
        img = np.zeros(floor_a.shape + (4,), np.float32)                     # BGRA
        img[..., :3] = np.array([40, 31, 24], np.float32)                    # 바닥 (BGR)
        img[..., :3] = img[..., :3] * (1 - wall_a[..., None]) + np.array([228, 208, 186], np.float32) * wall_a[..., None]
        img[..., 3] = np.maximum(floor_a * 255, wall_a * 255)
        img = img.clip(0, 255).astype(np.uint8)
        ok, png = cv2.imencode('.png', img)
        if ok:
            res = m.info.resolution
            self.map_png = png.tobytes()
            self.put('map', dict(res=res, ox=m.info.origin.position.x + c0 * res, oy=m.info.origin.position.y + r0 * res,
                                 w=int(c1 - c0), h=int(r1 - r0), v=time.time()))

    def on_path(self, m):
        pts = [(p.pose.position.x, p.pose.position.y) for p in m.poses]
        step = max(1, len(pts) // 150)
        self.put('path', [(round(x, 2), round(y, 2)) for x, y in pts[::step]] + ([tuple(round(v, 2) for v in pts[-1])] if pts else []))

    def on_people(self, m):
        self.put('people', [(round(p.position.x, 2), round(p.position.y, 2), round(yaw_of(p.orientation), 2)) for p in m.poses])

    def on_people_event(self, m):
        """걷는 사람이 알려 주는 쓰러짐 진행: going(걸어가는 중) → down → rising → 없음."""
        s = m.data
        phase = ('down' if s.startswith('쓰러짐:') else 'canceled' if s.startswith('쓰러짐 취소') else
                 'rising' if s.endswith('일어나는 중') else 'up' if '일어나서' in s else None)
        if phase:
            self.put('fall', dict(phase=phase, t=time.time(), text=s))
            self.fallen_active = phase == 'down'

    def on_image(self, key, m):
        now = time.time()
        if now - self.last_img_t.get(key, 0.0) < 1.0 / self.get_parameter('image_rate').value:
            return
        self.last_img_t[key] = now
        try:
            img = self.br.imgmsg_to_cv2(m, 'bgr8')
        except Exception:                                # noqa: BLE001 — 형식이 이상한 한 장은 버림
            return
        ok, jpg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 75])
        if ok:
            data = jpg.tobytes()
            with self.img_cond:
                self.jpeg[key] = (data, now)
                self.img_seq[key] = self.img_seq.get(key, 0) + 1
                self.img_cond.notify_all()

    def poll_robot(self):
        try:
            t = self.tf.lookup_transform('map', 'base_link', rclpy.time.Time())
        except Exception:                                # noqa: BLE001 — AMCL이 아직 없음
            return
        self.tf_stamp = t.header.stamp
        r = t.transform
        x, y, now = r.translation.x, r.translation.y, time.time()
        with self.lock:
            prev, tp = self.state['robot'], self.state['t_robot']
            if prev is not None and 0 < now - tp < 1.0:     # 위치 차이로 속도 (지수 평균)
                v = math.hypot(x - prev[0], y - prev[1]) / (now - tp)
                self.state['speed'] = round(0.6 * self.state['speed'] + 0.4 * v, 3)
            self.state['robot'] = (round(x, 3), round(y, 3), round(yaw_of(r.rotation), 3))
            self.state['t_robot'] = now

    def poll_scan(self):
        """라이다 점을 지도 좌표로 바꿔 둠. 그 점을 잰 시각의 자세로 바꿔야 지게차가 돌 때 점이 벽에서 밀리지 않음."""
        m, self.scan_msg = self.scan_msg, None
        if m is None:
            return
        now = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if now < self.sim_t - 5.0:                       # 시계가 뒤로 감 = 밖에서(factory.sh) 시뮬을 새로 켬 → 옛 위치·반출·비상정지를 비움
            self.get_logger().info('시뮬레이션이 새로 켜짐 → 화면 기록을 비움')
            self.reset_records(restart=True)
            self.estop_pub.publish(Bool(data=False))
        self.sim_t = now
        try:
            t = self.tf.lookup_transform('map', m.header.frame_id, rclpy.time.Time.from_msg(m.header.stamp))
        except Exception:                                # noqa: BLE001 — 그 시각 자세가 아직 없으면 최신 자세로
            try:
                t = self.tf.lookup_transform('map', m.header.frame_id, rclpy.time.Time())
            except Exception:                            # noqa: BLE001 — AMCL이 아직 없음
                return
        r = np.asarray(m.ranges, dtype=np.float64)
        ok = np.isfinite(r) & (r >= m.range_min) & (r <= m.range_max)
        a = m.angle_min + np.arange(len(r)) * m.angle_increment + yaw_of(t.transform.rotation)
        p = t.transform.translation
        xs, ys = p.x + r[ok] * np.cos(a[ok]), p.y + r[ok] * np.sin(a[ok])
        with self.lock:                                  # 첫 값은 라이다 자리, 나머지는 맞은 점
            self.state['scan'] = [(round(p.x, 2), round(p.y, 2))] + [(round(float(x), 2), round(float(y), 2)) for x, y in zip(xs, ys)]
            self.state['t_scan'] = time.time()

    def reset_records(self, restart=False):
        """화면 기록(경보·반출 기록·KPI 누적)을 비움. 시뮬을 다시 켤 때는 위치·경로·지도도 비움."""
        with self.lock:
            st = self.state
            st.update(alerts=[], reports=[], hotspots=[], fetch_log=[], fetch_hist=[], alert_count=[0, 0, 0], started=time.time(),
                      epoch=st['epoch'] + 1, speed=0.0)
            if restart:
                st.update(robot=None, path=[], people=[], scan=[], fetch=None, inventory=None, interlock=None, carton=None, fall=None)
                self.fetch_job = None
        if restart:
            self.tf.clear()                              # 시뮬 시각이 0으로 돌아가면 옛 TF가 새 TF를 막음

    def poll_restart(self):
        p = self.restart_proc
        if p is None:
            return
        if p.poll() is None:
            self.tf.clear()                              # 켜지는 동안엔 시뮬 시각이 0부터 다시 감 → 옛 TF 버림
            with self.lock:
                self.state['robot'] = None
            return
        self.tf.clear()
        self.restart_proc = None
        ok = p.returncode == 0
        self.reset_records(restart=False)
        with self.lock:
            self.state['sim'] = dict(phase='ready' if ok else 'failed', t=time.time(),
                                     message='시뮬레이션을 다시 켰습니다' if ok else '다시 켜기 실패 — ~/.cache/factory_amr_nav/web_restart.log 확인')

    def restart_sim(self):
        if self.restart_proc is not None:
            return dict(ok=False, message='이미 다시 켜는 중')
        if not os.path.isfile(self.factory_sh):
            return dict(ok=False, message=f'factory.sh를 못 찾음: {self.factory_sh}')
        person = False                                   # 지금 시뮬이 사람 포함으로 켜졌으면 그대로
        for pid in filter(str.isdigit, os.listdir('/proc')):
            try:
                with open(f'/proc/{pid}/cmdline', 'rb') as f:
                    if b'with_person:=true' in f.read():
                        person = True
                        break
            except OSError:
                pass
        log = open(os.path.expanduser('~/.cache/factory_amr_nav/web_restart.log'), 'w')
        sh = self.factory_sh
        cmd = f'"{sh}" stop; "{sh}" start --no-gui{" --person" if person else " --no-person"}'
        env = dict(os.environ, FACTORY_KEEP_WEB='1')    # factory.sh stop이 이 웹 서버까지 끄지 않게
        self.restart_proc = subprocess.Popen(['bash', '-c', cmd], stdout=log, stderr=subprocess.STDOUT,
                                             stdin=subprocess.DEVNULL, start_new_session=True, env=env)
        self.reset_records(restart=True)
        with self.lock:
            self.state['sim'] = dict(phase='restarting', t=time.time(), message='시뮬레이션을 다시 켜는 중 (1~2분)')
        return dict(ok=True, message='시뮬레이션을 끄고 다시 켭니다 (1~2분)' + (' · 사람 포함' if person else ''))

    def shutdown_all(self):
        """[종료]: factory.sh stop으로 시뮬레이션·Qt 화면을 끄고, 끝나면 이 웹 서버도 끈다."""
        if not os.path.isfile(self.factory_sh):
            return dict(ok=False, message=f'factory.sh를 못 찾음: {self.factory_sh}')
        if self.restart_proc is not None:
            return dict(ok=False, message='다시 켜는 중에는 종료할 수 없음 — 끝난 뒤 누르세요')

        def run():
            time.sleep(0.5)                          # 화면이 응답을 받을 시간
            log = open(os.path.expanduser('~/.cache/factory_amr_nav/web_shutdown.log'), 'w')
            env = dict(os.environ, FACTORY_KEEP_WEB='1')  # 자기 자신은 마지막에 스스로 끈다
            subprocess.run([self.factory_sh, 'stop'], stdout=log, stderr=subprocess.STDOUT,
                           stdin=subprocess.DEVNULL, env=env, timeout=120, check=False)
            self.get_logger().info('전부 종료 → 웹 서버도 끔')
            os.kill(os.getpid(), signal.SIGINT)      # rclpy가 받아 spin 종료 → main()이 웹 서버를 닫음
        threading.Thread(target=run, daemon=True).start()
        return dict(ok=True, message='전부 종료합니다')

    def set_fallen(self, on, auto_clear_sec=0, distance=2.6, drive=False):
        """걷는 사람 한 명이 지게차 앞에서 쓰러지거나 일어남. 걷는 사람이 없으면(--no-person) 누운 모형을 놓거나 치움."""
        with self.lock:
            walkers = bool(self.state['people'])
        if walkers:
            self.fall_pub.publish(String(data='rise' if not on else 'drive' if drive else 'now'))
            if on:
                self.put('fall', dict(phase='going', t=time.time(), text=''))
            self.fallen_active = bool(on)
            return dict(ok=True, fallen=bool(on), message='작업자 한 명이 지게차 앞으로 걸어와 쓰러집니다' if on else '쓰러진 작업자가 일어납니다')
        if self.fallen_timer is not None:
            self.fallen_timer.cancel()
            self.fallen_timer = None
        name = 'demo_fallen_person'
        if not on:
            subprocess.run(['gz', 'service', '-s', '/world/factory/remove', '--reqtype', 'gz.msgs.Entity',
                            '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', f'name: "{name}" type: MODEL'],
                           capture_output=True, text=True, check=False)
            self.fallen_active = False
            return dict(ok=True, fallen=False, message='쓰러진 작업자를 치웠습니다')
        with self.lock:
            rob = self.state.get('robot')
        if not rob:
            return dict(ok=False, message='지게차 위치를 아직 모릅니다')
        x, y, yaw = rob
        d = max(1.5, min(5.0, float(distance)))
        px = max(-9.2, min(5.2, x + d * math.cos(yaw)))
        py = max(-7.2, min(7.2, y + d * math.sin(yaw)))
        # 기존 것이 있으면 먼저 제거
        subprocess.run(['gz', 'service', '-s', '/world/factory/remove', '--reqtype', 'gz.msgs.Entity',
                        '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', f'name: "{name}" type: MODEL'],
                       capture_output=True, text=True, check=False)
        # actor_model.still()로 서 있는 자세 메쉬 확보
        pp_dir = os.path.join(os.path.dirname(self.factory_sh), 'src', 'safety_monitor', 'scripts', 'person_pose')
        uri = None
        try:
            import sys
            if pp_dir not in sys.path:
                sys.path.insert(0, pp_dir)
            from actor_model import still
            uri = still('worker_1')
        except Exception:                                # noqa: BLE001
            uri = 'model://worker_1/stand.dae'
        sdf_path = f'/tmp/{name}.sdf'
        with open(sdf_path, 'w') as f:
            f.write(f'<?xml version="1.0"?><sdf version="1.9"><model name="{name}"><static>true</static>'
                    f'<pose>{px:.3f} {py:.3f} 0.15 0 1.5708 {yaw + 1.5708:.3f}</pose><link name="l"><visual name="v">'
                    f'<geometry><mesh><uri>{uri}</uri></mesh></geometry></visual></link></model></sdf>')
        r = subprocess.run(['gz', 'service', '-s', '/world/factory/create', '--reqtype', 'gz.msgs.EntityFactory',
                            '--reptype', 'gz.msgs.Boolean', '--timeout', '3000',
                            '--req', f'sdf_filename: "{sdf_path}" name: "{name}"'],
                           capture_output=True, text=True, check=False)
        if 'true' not in (r.stdout or '').lower():
            return dict(ok=False, message='쓰러진 작업자 생성 실패 (Gazebo 응답 없음)')
        self.fallen_active = True
        if auto_clear_sec and auto_clear_sec > 0:
            self.fallen_timer = threading.Timer(float(auto_clear_sec), lambda: self.set_fallen(False))
            self.fallen_timer.daemon = True
            self.fallen_timer.start()
        return dict(ok=True, fallen=True, message=f'지게차 앞 {d:.1f} m에 쓰러진 작업자 배치'
                    + (f' ({int(auto_clear_sec)}초 뒤 자동 구조)' if auto_clear_sec else ''))

    def on_defect_debug(self, m):
        self.last_defect_cam_t = time.time()
        self.on_image('vision', m)

    def on_vision_fallback(self, m):
        if time.time() - self.last_defect_cam_t > 2.0:
            self.on_image('vision', m)

    def on_reject_event(self, m):
        data = self.loads(m.data)
        if not isinstance(data, dict):
            return
        lbl = str(data.get('label', 'defect'))
        lbl_ko = {'tear': '찢어진 상자(tear)', 'dent': '찌그러진 상자(dent)',
                  'size_out_of_spec': '규격 외 상자(size)'}.get(lbl, lbl)
        score = data.get('score')
        pct = f' {float(score)*100:.0f}%' if score is not None else ''
        # 실험 기능: 정상 상자·로봇팔도 불량으로 잘못 보는 일이 잦아 '정보' 등급 의심 알림으로만 남김 (로봇팔은 이 판정을 쓰지 않음)
        snap_id = self.save_snap('vision', 'cell')
        ev = dict(t=time.time(), level=0, type='CARTON_DEFECT', distance=-1.0, snap=snap_id,
                  message=f'[실험] YOLO 불량 의심: {lbl_ko}{pct}')
        with self.lock:
            self.state['alerts'] = ([ev] + self.state['alerts'])[:60]
            self.state['alert_count'][0] += 1
            d = self.state['defect']
            if d and d['phase'] == 'moving':
                self.state['defect'] = dict(d, label=lbl)

    def spawn_defect(self, kind='tear'):
        """컨베이어 상류에 3D 불량 상자(tear/dent/size_out_of_spec)를 스폰해 YOLO 검출을 시험 (분류가 쉴 때만)."""
        kind = kind if kind in ('tear', 'dent', 'size_out_of_spec') else 'tear'
        with self.lock:
            sort_state = (self.state['inventory'] or {}).get('sort_state')
            moving = (self.state['defect'] or {}).get('phase') == 'moving'
            if moving:
                return dict(ok=False, message='앞서 넣은 불량 상자가 아직 이동 중입니다')
            if self.state['e_stop']:
                return dict(ok=False, message='비상정지를 먼저 해제하세요')
            if sort_state not in ('IDLE', 'DONE'):
                return dict(ok=False, message='분류가 끝난 뒤에 넣을 수 있습니다')
        self.defect_seq += 1
        name = f'defect_{kind}_{self.defect_seq}'
        colors = [
            ('0.04 0.12 0.85 1', '파랑'),
            ('0.85 0.06 0.06 1', '빨강'),
            ('0.06 0.68 0.14 1', '초록'),
            ('0.90 0.78 0.04 1', '노랑'),
        ]
        rgba, color_ko = colors[(self.defect_seq - 1) % len(colors)]
        if kind == 'size_out_of_spec':
            sx, sy, sz = 0.29, 0.19, 0.13
            extra = (
                '<visual name="strap1"><pose>-0.06 0 0.002 0 0 0</pose>'
                '<geometry><box><size>0.024 0.194 0.132</size></box></geometry>'
                '<material><ambient>0.44 0.30 0.19 1</ambient><diffuse>0.44 0.30 0.19 1</diffuse></material></visual>'
                '<visual name="strap2"><pose>0.06 0 0.002 0 0 0</pose>'
                '<geometry><box><size>0.024 0.194 0.132</size></box></geometry>'
                '<material><ambient>0.44 0.30 0.19 1</ambient><diffuse>0.44 0.30 0.19 1</diffuse></material></visual>'
            )
        elif kind == 'dent':
            sx, sy, sz = 0.20, 0.13, 0.12
            extra = (
                '<visual name="dent_crease"><pose>0.02 0.01 0.062 0 0 0.55</pose>'
                '<geometry><box><size>0.14 0.028 0.012</size></box></geometry>'
                '<material><ambient>0.10 0.11 0.13 1</ambient><diffuse>0.10 0.11 0.13 1</diffuse></material></visual>'
                '<visual name="dent_corner"><pose>0.065 0.035 0.056 0.25 -0.25 0.4</pose>'
                '<geometry><box><size>0.075 0.065 0.022</size></box></geometry>'
                '<material><ambient>0.14 0.15 0.18 1</ambient><diffuse>0.14 0.15 0.18 1</diffuse></material></visual>'
            )
        else:  # tear
            sx, sy, sz = 0.20, 0.13, 0.12
            extra = (
                '<visual name="tear_kraft"><pose>0 0 0.062 0 0 0.12</pose>'
                '<geometry><box><size>0.165 0.052 0.010</size></box></geometry>'
                '<material><ambient>0.46 0.28 0.17 1</ambient><diffuse>0.46 0.28 0.17 1</diffuse></material></visual>'
                '<visual name="tear_cavity"><pose>0 0 0.064 0 0 0.12</pose>'
                '<geometry><box><size>0.135 0.024 0.010</size></box></geometry>'
                '<material><ambient>0.13 0.09 0.07 1</ambient><diffuse>0.13 0.09 0.07 1</diffuse></material></visual>'
                '<visual name="tear_flap"><pose>0.035 -0.042 0.069 -0.25 0.12 0.35</pose>'
                '<geometry><box><size>0.075 0.042 0.008</size></box></geometry>'
                '<material><ambient>0.56 0.36 0.22 1</ambient><diffuse>0.56 0.36 0.22 1</diffuse></material></visual>'
            )
        sdf_path = f'/tmp/{name}.sdf'
        with open(sdf_path, 'w') as f:
            f.write(
                f'<?xml version="1.0"?><sdf version="1.9"><model name="{name}">'
                f'<pose>0.75 0.72 0.615 0 0 1.50</pose><link name="carton">'
                f'<inertial><mass>1.0</mass><inertia><ixx>0.003</ixx><iyy>0.005</iyy><izz>0.005</izz></inertia></inertial>'
                f'<collision name="c"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>'
                f'<visual name="v"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>'
                f'<material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material></visual>'
                f'{extra}</link></model></sdf>'
            )
        r = subprocess.run(['gz', 'service', '-s', '/world/factory/create', '--reqtype', 'gz.msgs.EntityFactory',
                            '--reptype', 'gz.msgs.Boolean', '--timeout', '3000',
                            '--req', f'sdf_filename: "{sdf_path}" name: "{name}"'],
                           capture_output=True, text=True, check=False)
        if 'true' not in (r.stdout or '').lower():
            return dict(ok=False, message='불량 상자 생성 실패 (Gazebo 응답 없음)')

        self.put('defect', dict(kind=kind, phase='moving', label=None, in_bin=None))
        threading.Thread(target=self.drive_defect, args=(name,), daemon=True).start()
        kind_ko = {'tear': '찢어진 상자', 'dent': '찌그러진 상자', 'size_out_of_spec': '규격 외 상자'}[kind]
        return dict(ok=True, kind=kind, message=f'{color_ko} {kind_ko} 투입 (YOLO 검출 시험 · 로봇팔은 쉬는 중)')

    def drive_defect(self, name):
        """분류가 쉬는 동안만 벨트를 돌려 불량 상자를 불량함까지 보내고, 도착하면 잠깐 보여준 뒤 지운다.
        시뮬레이션이 느릴 수 있어 시간이 아니라 상자 위치로 도착을 판단한다 (120초 안에 못 가면 포기하고 지움).
        로봇팔은 /conveyor/cmd_vel 발행자가 하나일 때만 집으므로, 발행자는 여기서만 만들고 끝나면 없앤다."""
        in_bin, pos = False, None
        pub = self.create_publisher(Float64, '/conveyor/cmd_vel', 10)
        done = threading.Event()

        def belt():                                      # 위치를 묻는 동안에도 벨트가 끊기지 않게 따로 돌림
            while not done.is_set():
                pub.publish(Float64(data=0.22))          # 벨트 노드가 10 Hz로 보내는 0보다 자주 보냄
                time.sleep(0.01)
            pub.publish(Float64(data=0.0))
            time.sleep(0.1)

        th = threading.Thread(target=belt, daemon=True)
        th.start()
        t_end = time.time() + 120.0
        while time.time() < t_end and not in_bin:
            with self.lock:
                running = (self.state['inventory'] or {}).get('sort_state') == 'RUNNING'
                if self.state['e_stop'] or running:
                    break
            time.sleep(0.5)
            pos = self.model_position(name) or pos
            in_bin = pos is not None and abs(pos[0] - 0.85) < 0.35 and -2.15 < pos[1] < -1.45 and pos[2] < 0.58   # 벨트 위는 0.61
        done.set()
        th.join(timeout=2.0)
        self.destroy_publisher(pub)
        where = '위치 모름' if pos is None else '({:.2f}, {:.2f}, {:.2f})'.format(*pos)
        self.get_logger().info(f'{name} 마지막 위치 {where}, 불량함 {"도착" if in_bin else "도착 못 함"}')
        if in_bin:
            time.sleep(2.0)
        try:                                             # 남겨 두면 다음 분류와 불량함을 막으므로 늘 지움
            subprocess.run(['gz', 'service', '-s', '/world/factory/remove', '--reqtype', 'gz.msgs.Entity',
                            '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', f'name: "{name}" type: MODEL'],
                           capture_output=True, timeout=8, check=False)
        except (subprocess.TimeoutExpired, OSError) as e:
            self.get_logger().warn(f'불량 상자 지우기 실패: {e}')
        with self.lock:
            self.state['defect'] = dict(self.state['defect'], phase='done', in_bin=in_bin)

    def model_position(self, name):
        """Gazebo 모델의 (x, y, z). 못 읽으면 None."""
        try:
            r = subprocess.run(['gz', 'model', '-m', name, '-p'], capture_output=True, text=True, timeout=8, check=False)
        except (subprocess.TimeoutExpired, OSError):
            return None
        rows = re.findall(r'\[\s*(-?[\d.e-]+)\s+(-?[\d.e-]+)\s+(-?[\d.e-]+)\s*\]', r.stdout)
        return tuple(float(v) for v in rows[0]) if rows else None

    def snapshot(self):
        with self.lock:                                  # 목록은 복사해서 잠금 밖에서 JSON으로 바꿔도 안전하게
            s = {k: (list(v) if isinstance(v, list) else v) for k, v in self.state.items()}
        now = time.time()
        s['now'] = now
        t_inv, t_rob = s.pop('t_inventory'), s.pop('t_robot')
        s['inventory_age'] = now - t_inv if s['inventory'] else None
        s['robot_age'] = now - t_rob if s['robot'] else None
        if now - s.pop('t_scan') > 2.0:                  # 라이다가 끊기면 옛 점을 보이지 않음
            s['scan'] = []
        s['cams'] = {k: round(now - t, 1) for k, (_, t) in self.jpeg.items()}
        return s

    # ------------------------------------------------------------------ 명령 (웹 요청 스레드에서 부름)
    def call(self, client, req, timeout=10.0):
        if not client.wait_for_service(timeout_sec=2.0):
            return None, f'{client.srv_name} 서비스가 없음 (해당 노드가 꺼져 있음)'
        fut = client.call_async(req)
        t0 = time.time()
        while not fut.done():
            if time.time() - t0 > timeout:
                return None, f'{client.srv_name} 응답 없음 ({timeout:.0f}초)'
            time.sleep(0.02)
        return fut.result(), None

    def copilot_answer(self, q):
        """작업 보조 답변. LLM이 아니라 핵심어 규칙으로 답함 (복합 워크플로우·업무 추천·위험구역 진단·인수인계서)."""
        t0 = time.time()
        text = q.replace(' ', '')
        snap = self.snapshot()
        inv = snap.get('inventory') or {}
        counts = inv.get('counts') or [0, 0, 0, 0]
        outbound_free = int(inv.get('outbound_free', 4))
        alerts = snap.get('alerts') or []
        nm = snap.get('hotspots') or []
        hist = snap.get('fetch_hist') or []
        ko_map = {'BLUE': '파랑', 'RED': '빨강', 'GREEN': '초록', 'YELLOW': '노랑'}

        def zone_name(x, y):
            if abs(x) <= 2.2 and abs(y) <= 2.2:
                return '중앙 분류 셀 주변'
            if -3.2 <= y <= -0.8:
                return '중앙 횡단보도 구역'
            if y < -3.2:
                return '하단 출고장 통로'
            return '좌측 통로' if x < 0 else '우측 통로'

        # 0) 멈추라는 말은 다른 핵심어("위험")보다 먼저. LLM을 기다리지 않고 바로 버튼을 안내
        if '분류' not in text and re.search(r'멈춰|세워|정지(해|시켜)', text):
            return dict(ok=True, answer='저는 지게차를 직접 멈출 수 없습니다. 급하면 화면 위 [비상정지]를 바로 누르세요.', error='',
                        backend='copilot', latency=round(time.time() - t0, 2), tools=[], proposed='')
        # "분류 안 하고 출고해줘", "분류하고 출고는 하지 마"는 복합 작업이 아님 → 지게차 에이전트가 답함
        no_flow = re.search(r'분류(는|은|를)?(안|하지|말고|없이|빼고|취소|멈)|(반출|출고)(는|은|를|을)?(하지|안|말고|취소)|(옮기|가져오)지', text)

        # 1) 복합 워크플로우 편성 ("4개 분류하고 바로 출고해줘")
        if ('분류' in text) and not no_flow and any(k in text for k in ('출고', '반출', '가져', '옮겨')):
            m = re.search(r'(\d+)', q)
            n = max(1, min(12, int(m.group(1)))) if m else 4
            ans = (
                f"[AI 작업 계획 수립]\n"
                f"1단계: UR10e 분류 셀에서 상자 {n}개를 무정지 추적 픽으로 분류합니다.\n"
                f"2단계: 분류 완료 즉시 가장 많이 쌓인 색 팔레트를 선택해 출고장으로 자동 반출합니다.\n"
                f"아래 [복합 작업 승인]을 누르시면 1→2단계를 연속 실행합니다."
            )
            return dict(ok=True, answer=ans, error='', backend='copilot', latency=round(time.time() - t0, 2),
                        tools=['analyze_inventory', 'plan_workflow'], proposed=f'WORKFLOW:SORT_FETCH:{n}')

        # 2) 작업자 다음 작업 추천 ("지금 뭐부터 하면 돼?", "추천해줘")
        if any(k in text for k in ('뭐부터', '할일', '추천', '다음작업', '뭐할까', '뭘해야')):
            if snap.get('e_stop'):
                ans = "[AI 업무 추천] 현재 비상정지가 켜져 있습니다. 현장 안전을 확인한 뒤 상단 [비상정지]를 해제해 주세요."
                return dict(ok=True, answer=ans, error='', backend='copilot', latency=round(time.time() - t0, 2),
                            tools=['get_safety_state'], proposed='')
            best_i = max(range(4), key=lambda i: counts[i])
            best_c, best_n = COLORS[best_i], counts[best_i]
            if best_n > 0 and outbound_free > 0:
                ans = (
                    f"[AI 업무 추천]\n"
                    f"현재 {ko_map[best_c]} 팔레트에 {best_n}/8개가 가장 많이 적재되어 있고, 출고장 빈 칸은 {outbound_free}칸입니다.\n"
                    f"→ {ko_map[best_c]} 팔레트를 먼저 출고하면 분류 셀 병목 없이 연속 작업이 가능합니다."
                )
                return dict(ok=True, answer=ans, error='', backend='copilot', latency=round(time.time() - t0, 2),
                            tools=['get_sorting_status', 'recommend_next_action'], proposed=f'FETCH:{best_c}')
            ans = (
                f"[AI 업무 추천]\n"
                f"현재 팔레트 재고가 비어 있습니다 (총 {sum(counts)}개). 상자 4개 분류를 먼저 시작하는 것을 권장합니다."
            )
            return dict(ok=True, answer=ans, error='', backend='copilot', latency=round(time.time() - t0, 2),
                        tools=['get_sorting_status', 'recommend_next_action'], proposed='SORT:4')

        # 3) 위험 구역 AI 자동 진단 & 안전 컨설팅 ("어느 구역이 제일 위험해?", "안전 점검")
        if any(k in text for k in ('위험', '안전점검', '안전진단', '히트맵', '불량률', '아차사고')):
            z_counts = {}
            for pt in nm:
                zn = zone_name(pt[0], pt[1])
                z_counts[zn] = z_counts.get(zn, 0) + 1
            top_zone = max(z_counts.items(), key=lambda kv: kv[1]) if z_counts else None
            fallen_n = sum(1 for a in alerts if a.get('type') == 'PERSON_FALLEN')
            blind_n = sum(1 for a in alerts if a.get('type') == 'PERSON_UNAWARE')
            cell_n = sum(1 for a in alerts if a.get('type') == 'CELL_INTRUSION')
            defect_n = sum(1 for a in alerts if a.get('type') == 'CARTON_DEFECT')
            ans = (
                f"[AI 안전·품질 진단 리포트]\n"
                + (f"• 경보가 가장 많은 곳: {top_zone[0]} ({top_zone[1]}건)\n" if top_zone else "• 아직 감속·정지 경보 기록이 없습니다.\n") +
                f"• 최근 경보 {len(alerts)}건 중: 쓰러짐 {fallen_n}건 · 등 돌림 {blind_n}건 · 셀 침입 {cell_n}건\n"
                f"• YOLO 불량 의심(실험 기능, 오검출 포함): {defect_n}건\n"
                + (f"• 권고: {top_zone[0]}에서 서행하고 현장을 확인하세요." if top_zone else "")
            )
            return dict(ok=True, answer=ans, error='', backend='copilot', latency=round(time.time() - t0, 2),
                        tools=['analyze_nearmiss_heatmap', 'audit_defect_rate'], proposed='VIEW:HEATMAP')

        # 4) 교대 인수인계서 자동 작성 ("인수인계서 써줘", "오늘 작업 정리")
        if any(k in text for k in ('인수인계', '작업정리', '교대', '오늘요약', '근무정리')):
            up_min = max(1, int((time.time() - snap['started']) / 60))
            done_fetch = sum(1 for h in hist if h.get('result') == 'DONE')
            defect_n = sum(1 for a in alerts if a.get('type') == 'CARTON_DEFECT')
            ac = snap.get('alert_count') or [0, 0, 0]
            inv_str = ', '.join(f'{ko_map[c]} {counts[i]}/8' for i, c in enumerate(COLORS))
            ans = (
                f"[교대 인수인계서 · 가동 {up_min}분]\n"
                f"1. 분류 실적: 정상 {inv.get('processed', 0)}개 완료 · YOLO 불량 의심 {defect_n}건(실험) · 벨트 정지 {inv.get('conveyor_stops', 0)}회\n"
                f"2. 현재 재고: {inv_str} (출고장 빈 칸 {outbound_free}/4)\n"
                f"3. 지게차 반출: 완료 {done_fetch}회 / 전체 {len(hist)}회\n"
                f"4. 안전 요약: 긴급정지 {ac[2]}회 · 감속경보 {ac[1]}회 · 비상정지 {'켜짐' if snap.get('e_stop') else '해제'}\n"
                f"5. 다음 교대 주의: 히트맵 위험 구역 확인 및 6/8 이상 적재 팔레트 우선 반출 권장."
            )
            return dict(ok=True, answer=ans, error='', backend='copilot', latency=round(time.time() - t0, 2),
                        tools=['get_sorting_status', 'get_fetch_history', 'generate_handover'], proposed='OPEN:BRIEFING')

        return None

    def command(self, name, body):
        if name == 'sort':
            with self.lock:
                if (self.state['defect'] or {}).get('phase') == 'moving':
                    return dict(ok=False, message='불량 상자가 벨트를 지나가는 중입니다. 잠시 뒤 시작하세요')
            n = int(body.get('count', 4))
            if not 1 <= n <= 48:
                return dict(ok=False, message='분류 수량은 1 ~ 48개')
            r, err = self.call(self.cli_start, StartSorting.Request(target_count=n))
            return dict(ok=bool(r and r.accepted), message=err or r.message)
        if name == 'sort_stop':
            r, err = self.call(self.cli_stop, Trigger.Request())
            return dict(ok=bool(r and r.success), message=err or r.message)
        if name == 'fetch':
            c = str(body.get('color', '')).upper()
            if c not in COLORS:
                return dict(ok=False, message=f'모르는 색: {c}')
            r, err = self.call(self.cli_fetch[c], Trigger.Request())
            return dict(ok=bool(r and r.success), message=err or r.message)
        if name == 'cancel':
            # 분류 관리자는 지금 반출의 goal_id가 맞아야 취소를 받아 줌 (ACCEPTED 때 fetch_status에 실림)
            gid = (self.state.get('fetch') or {}).get('goal_id')
            if not gid:
                return dict(ok=False, message='취소할 반출이 없음 (아직 승인 전이거나 끝남)')
            req = CancelGoal.Request()
            req.goal_info.goal_id.uuid = [int(b) for b in gid]
            r, err = self.call(self.cli_cancel, req)
            return dict(ok=bool(r and r.return_code == 0), message=err or ('취소 요청 보냄' if r.return_code == 0 else f'취소 거절 (코드 {r.return_code})'))
        if name == 'estop':
            on = bool(body.get('on', True))
            self.estop_pub.publish(Bool(data=on))
            return dict(ok=True, message='비상정지' if on else '비상정지 해제')
        if name == 'surprise':
            self.surprise_pub.publish(Empty())
            return dict(ok=True, message='돌발 보행자 요청 (사람 포함 실행에서만 동작)')
        if name == 'fallen':
            on = body.get('on')
            if on is None:
                on = not self.fallen_active
            return self.set_fallen(bool(on), auto_clear_sec=float(body.get('auto_clear_sec', 0) or 0),
                                   distance=float(body.get('distance', 2.6) or 2.6), drive=bool(body.get('drive')))
        if name == 'defect':
            return self.spawn_defect(str(body.get('kind', 'tear')))
        if name == 'reset_view':
            self.reset_records()
            return dict(ok=True, message='화면 기록을 비웠습니다')
        if name == 'reloc':
            sb = self.standby
            m = PoseWithCovarianceStamped()
            m.header.frame_id = 'map'
            if self.tf_stamp is not None:                # AMCL은 시뮬레이션 시각을 씀
                m.header.stamp = self.tf_stamp
            m.pose.pose.position.x, m.pose.pose.position.y = float(sb['x']), float(sb['y'])
            m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(sb['yaw'] / 2), math.cos(sb['yaw'] / 2)
            m.pose.covariance[0] = m.pose.covariance[7] = 0.25
            m.pose.covariance[35] = 0.068
            self.init_pub.publish(m)
            return dict(ok=True, message='대기점 위치로 AMCL 초기 위치를 보냈습니다')
        if name == 'restart':
            return self.restart_sim()
        if name == 'shutdown':
            return self.shutdown_all()
        if name == 'ask':
            q = str(body.get('question', '')).strip()
            if not q:
                return dict(ok=False, message='질문이 비어 있음')
            cop = self.copilot_answer(q)
            if cop is not None:
                return cop
            r, err = self.call(self.cli_agent, AskAgent.Request(question=q), timeout=90.0)
            if err:
                return dict(ok=False, message=err)
            return dict(ok=r.success, answer=r.answer, error=r.error, backend=r.backend, latency=round(r.latency, 1),
                        tools=list(r.tools_used), proposed=r.proposed_action)
        return dict(ok=False, message=f'모르는 명령: {name}')


def jsonable(o):
    """numpy 숫자(uint32 등)가 섞여도 JSON으로 보냄."""
    return o.item() if hasattr(o, 'item') else str(o)


def make_handler(node, web_dir):
    pages = {'/': 'index.html', '/index.html': 'index.html', '/app.js': 'app.js', '/style.css': 'style.css'}
    types = {'.html': 'text/html; charset=utf-8', '.js': 'text/javascript; charset=utf-8', '.css': 'text/css; charset=utf-8'}

    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, *args):                    # 요청마다 찍히는 줄은 끔
            pass

        def send(self, code, ctype, data, extra=()):
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            for k, v in extra:
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            path = self.path.split('?')[0]
            if path in pages:
                fn = os.path.join(web_dir, pages[path])
                with open(fn, 'rb') as f:
                    self.send(200, types[os.path.splitext(fn)[1]], f.read())
            elif path == '/layout.json':
                self.send(200, 'application/json', json.dumps(node.layout).encode())
            elif path == '/map.png':
                if node.map_png is None:
                    self.send(404, 'text/plain', b'no map yet')
                else:
                    self.send(200, 'image/png', node.map_png)
            elif path.startswith('/cam/') and path.endswith('.jpg'):
                item = node.jpeg.get(path[5:-4])
                if item is None:
                    self.send(404, 'text/plain', b'no image yet')
                else:
                    self.send(200, 'image/jpeg', item[0])
            elif path.startswith('/cam/') and path.endswith('.mjpg'):
                self.stream_mjpg(path[5:-5])
            elif path.startswith('/snap/') and path.endswith('.jpg'):
                data = node.snaps.get(path[6:-4])
                if data is None:
                    self.send(404, 'text/plain', b'no snapshot')
                else:
                    self.send(200, 'image/jpeg', data)
            elif path == '/events':
                self.stream()
            else:
                self.send(404, 'text/plain', b'not found')

        def stream_mjpg(self, key):
            """MJPEG 스트림: ROS에서 새 프레임이 들어오는 즉시 지연 없이 보낸다."""
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Connection', 'keep-alive')
            self.end_headers()
            last_seq = -1
            try:
                while rclpy.ok():
                    with node.img_cond:
                        node.img_cond.wait_for(lambda: node.img_seq.get(key, -1) != last_seq or not rclpy.ok(), timeout=2.0)
                        if not rclpy.ok():
                            break
                        seq = node.img_seq.get(key, -1)
                        if seq == last_seq:
                            continue
                        item = node.jpeg.get(key)
                        last_seq = seq
                    if item is None:
                        continue
                    data = item[0]
                    hdr = f'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: {len(data)}\r\n\r\n'.encode()
                    self.wfile.write(hdr + data + b'\r\n')
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass

        def stream(self):
            """SSE: 상태를 0.2초마다 보낸다. 브라우저가 닫히면 끝."""
            self.send_response(200)
            self.send_header('Content-Type', 'text/event-stream')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Connection', 'keep-alive')
            self.end_headers()
            try:
                while rclpy.ok():
                    data = json.dumps(node.snapshot(), ensure_ascii=False, default=jsonable)
                    self.wfile.write(f'data: {data}\n\n'.encode())
                    self.wfile.flush()
                    time.sleep(0.2)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def do_POST(self):
            path = self.path.split('?')[0]
            if not path.startswith('/api/'):
                self.send(404, 'text/plain', b'not found')
                return
            n = int(self.headers.get('Content-Length') or 0)
            try:
                body = json.loads(self.rfile.read(n) or b'{}')
            except ValueError:
                body = {}
            try:
                res = node.command(path[5:], body)
            except Exception as e:                       # noqa: BLE001 — 화면에 이유를 보여 줌
                res = dict(ok=False, message=f'오류: {e}')
            node.get_logger().info(f'웹 명령 {path[5:]} {body} → {res.get("message", res.get("answer", ""))[:80]}')
            self.send(HTTPStatus.OK, 'application/json', json.dumps(res, ensure_ascii=False).encode())

    return Handler


def main():
    rclpy.init()
    node = WebBridge()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    web_dir = os.path.join(get_package_share_directory('factory_web'), 'web')
    port = node.get_parameter('port').value
    httpd = ThreadingHTTPServer(('0.0.0.0', port), make_handler(node, web_dir))
    httpd.daemon_threads = True

    def spin():                                      # Ctrl+C는 rclpy가 받아 spin만 끝냄 → 웹 서버도 같이 끝냄
        while rclpy.ok():
            try:
                ex.spin()
                break
            except (KeyboardInterrupt, ExternalShutdownException):
                break
            except Exception:                            # noqa: BLE001 — 콜백 하나의 오류로 화면 전체가 굳지 않게 계속 받음
                node.get_logger().error('콜백 오류 (계속 실행):\n' + traceback.format_exc())
        threading.Thread(target=httpd.shutdown, daemon=True).start()
    threading.Thread(target=spin, daemon=True).start()
    node.get_logger().info(f'웹 관제 화면: http://localhost:{port}')
    try:
        httpd.serve_forever()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        httpd.server_close()
        ex.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
