"""Gazebo 안에서 걷는 사람(actor)을 움직이는 플러그인 (PythonSystemLoader가 불러옴). 판단은 people_brain.py.

  world 파일: <plugin filename="gz-sim-python-system-loader-system" name="gz::sim::systems::PythonSystemLoader">
                <module_name>people_controller</module_name></plugin>
  받기  /world/factory/dynamic_pose/info : 지게차 실제 위치 (사람이 '눈으로 보는' 지게차)
        /people/surprise (gz.msgs.Empty) : 돌발 보행자 요청
        /people/fall (gz.msgs.StringMsg) : 쓰러짐. 'now' 지게차 앞으로 걸어와 쓰러짐, 'drive' 지게차가 달릴 때까지 기다렸다 그 앞에서, 'rise' 일어남
        /people/horn (gz.msgs.Empty)     : 지게차 경적 → 가까운 사람이 지게차를 의식함
        /people/set (gz.msgs.Pose_V)     : 사람을 직접 놓기 (학습 사진용). 이름 = 'worker_1|walk|2.31'(동작|동작 시각).
                                           한 번 받으면 그 뒤로 스스로 걷지 않음
  보냄  /people/poses (gz.msgs.Pose_V, 10 Hz): 사람 실제 위치 (관제 GUI 지도 표시·시험용)
        /people/event (gz.msgs.StringMsg): 멈춤·비켜섬·돌발 글 (관제 GUI 표시)
  ROS 연결은 forklift_navigation/launch/sim_nav.launch.py 의 make_bridge_config
환경변수 FACTORY_PEOPLE_SEED: 같은 길을 다시 보고 싶을 때 씨앗 번호 (안 정하면 매번 다름, 시작할 때 번호를 출력)
"""
import datetime
import json
import math
import os
import sys
import threading

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from gz.math7 import Pose3d, Quaterniond, Vector3d  # noqa: E402
from gz.msgs10.empty_pb2 import Empty  # noqa: E402
from gz.msgs10.pose_v_pb2 import Pose_V  # noqa: E402
from gz.msgs10.stringmsg_pb2 import StringMsg  # noqa: E402
from gz.sim8 import Actor, K_NULL_ENTITY, World, world_entity  # noqa: E402
from gz.transport13 import AdvertiseMessageOptions, Node, SubscribeOptions  # noqa: E402
from people_brain import Crowd  # noqa: E402

NAMES = ['worker_1', 'worker_2', 'worker_3']            # 스스로 걷는 사람
EXTRA = [f'worker_{i}' for i in range(4, 9)]            # 학습 사진용 (FACTORY_PEOPLE_ALL=true일 때만 world에 있음)
HZ = 30.0                               # 움직이는 주기
# 동작 파일의 길이[s]와, 1 m 걸을 때 넘길 동작 시간[s] (발이 미끄러져 보이지 않게)
LENGTH = {'walk': 5.79, 'run': 7.87, 'stand': 8.29}
PER_M = {'walk': 0.85, 'run': 0.45}


def hips(name):
    """동작별 엉덩이 높이 [m]: 사람마다 다리 길이가 달라 발이 바닥에 닿는 높이가 다름."""
    with open(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'models', name, 'worker.json')) as f:
        return json.load(f)['hip']


def fall_root(name):
    """쓰러짐 동작의 (시각, 앞뒤 이동, 엉덩이 높이, 기울기) 표. scripts/make_fall.py가 만듦."""
    with open(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'models', name, 'fall.json')) as f:
        return json.load(f)['root']


def at_time(root, t):
    k = t / (root[1][0] - root[0][0])
    i = min(int(k), len(root) - 2)
    a = min(k - i, 1.0)
    return [p + (q - p) * a for p, q in zip(root[i][1:], root[i + 1][1:])]


def gz_vec(p):
    return Vector3d(p.x, p.y, p.z)


class People:
    def __init__(self):
        self.actors, self.crowd = {}, None
        self.next_t, self.last_t, self.pub_t = 0.0, None, 0.0
        self.anim = {n: ['stand', 0.0] for n in NAMES + EXTRA}
        self.hip = {n: hips(n) for n in NAMES}
        self.fall_root = {n: fall_root(n) for n in NAMES}
        self.fall_ask = []
        self.lock = threading.Lock()
        self.robot, self.prev, self.ask, self.horn = None, None, False, False
        self.manual = None

    def configure(self, entity, sdf, ecm, event_mgr):
        seed = os.environ.get('FACTORY_PEOPLE_SEED', '')
        self.crowd = Crowd(NAMES, int(seed) if seed.isdigit() else None)
        self.node = Node()
        opts = SubscribeOptions()
        opts.msgs_per_sec = 20
        self.node.subscribe(Pose_V, '/world/factory/dynamic_pose/info', self.on_pose, opts)
        self.node.subscribe(Empty, '/people/surprise', self.on_surprise)
        self.node.subscribe(Empty, '/people/horn', self.on_horn)
        self.node.subscribe(StringMsg, '/people/fall', self.on_fall)
        self.node.subscribe(Pose_V, '/people/set', self.on_set)
        self.pub = self.node.advertise('/people/poses', Pose_V, AdvertiseMessageOptions())
        self.pub_event = self.node.advertise('/people/event', StringMsg, AdvertiseMessageOptions())
        print(f'[people] 걷는 사람 {len(NAMES)}명 시작, 씨앗 {self.crowd.seed}', flush=True)

    def on_surprise(self, _msg):
        self.ask = True

    def on_fall(self, msg):
        self.fall_ask.append(msg.data)

    def on_horn(self, _msg):
        self.horn = True

    def on_set(self, msg):
        self.manual = [(*p.name.split('|'), p.position, p.orientation) for p in msg.pose]

    def on_pose(self, msg):
        for ps in msg.pose:
            if ps.name == 'forklift':
                q, t = ps.orientation, msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                x, y = ps.position.x, ps.position.y
                with self.lock:
                    if self.prev is None or t < self.prev[0]:
                        self.prev, self.robot = (t, x, y, yaw), (x, y, yaw, 0.0, 0.0)
                    elif t - self.prev[0] >= 0.1:          # 0.1초 이상 차이로 속도 계산
                        dt = t - self.prev[0]
                        v = ((x - self.prev[1]) * math.cos(yaw) + (y - self.prev[2]) * math.sin(yaw)) / dt
                        w = math.remainder(yaw - self.prev[3], 2 * math.pi) / dt
                        self.prev, self.robot = (t, x, y, yaw), (x, y, yaw, v, w)
                return

    def pre_update(self, info, ecm):
        if info.paused:
            return
        t = info.sim_time.total_seconds()
        if t < self.next_t:
            return
        dt = min(t - self.last_t, 0.1) if self.last_t is not None else 1 / HZ
        self.last_t, self.next_t = t, t + 1 / HZ - 1e-6
        if not self.actors:
            world = World(world_entity(ecm))
            for n in NAMES + EXTRA:
                e = world.actor_by_name(ecm, n)
                if e != K_NULL_ENTITY:
                    self.actors[n] = Actor(e)
        if self.manual is not None:
            for n, name, at, pos, q in self.manual:
                a = self.actors.get(n)
                if a is None:
                    continue
                if self.anim[n][0] != name:
                    self.anim[n] = [name, 0.0]
                    a.set_animation_name(ecm, name)
                a.set_animation_time(ecm, datetime.timedelta(seconds=float(at)))
                a.set_trajectory_pose(ecm, Pose3d(gz_vec(pos), Quaterniond(q.w, q.x, q.y, q.z)))
            return
        with self.lock:
            robot, ask, self.ask = self.robot, self.ask, False
        if ask:
            self.crowd.surprise(t)
        horn, self.horn = self.horn, False
        heard = self.crowd.horn(t, robot) if horn else None
        said = [heard] if heard else []
        while self.fall_ask:
            ask = self.fall_ask.pop(0)
            e = self.crowd.rise(t) if ask == 'rise' else self.crowd.fall(t, ask == 'drive')
            said += [e] if e else []
        for e in said + self.crowd.step(t, dt, robot):
            print(f'[people] {t:.1f}s {e}', flush=True)
            self.pub_event.publish(StringMsg(data=e))
        for p in self.crowd.people:
            a = self.actors.get(p.name)
            if a is None:
                continue
            if p.fall_t is not None:                       # 쓰러짐: 관절은 동작 파일, 높이·기울기·앞뒤 이동은 여기서
                if self.anim[p.name][0] != 'fall':
                    self.anim[p.name] = ['fall', 0.0]
                    a.set_animation_name(ecm, 'fall')
                a.set_animation_time(ecm, datetime.timedelta(seconds=p.fall_t))
                dx, z, pitch = at_time(self.fall_root[p.name], p.fall_t)
                a.set_trajectory_pose(ecm, Pose3d(p.x + dx * math.cos(p.yaw), p.y + dx * math.sin(p.yaw), z, 0, pitch, p.yaw))
                continue
            name = 'run' if p.v > 1.6 else 'walk' if p.v > 0.12 else 'stand'
            an = self.anim[p.name]
            if an[0] != name:
                an[0], an[1] = name, 0.0
                a.set_animation_name(ecm, name)
            step = dt if name == 'stand' else p.v * dt * PER_M[name] * (-1 if p.back else 1)     # 뒷걸음질은 거꾸로 재생
            an[1] = (an[1] + step) % LENGTH[name]
            a.set_animation_time(ecm, datetime.timedelta(seconds=an[1]))
            a.set_trajectory_pose(ecm, Pose3d(p.x, p.y, self.hip[p.name][name], 0, 0, p.yaw))
        if t - self.pub_t >= 0.1 or t < self.pub_t:
            self.pub_t = t
            m = Pose_V()
            m.header.stamp.sec, m.header.stamp.nsec = int(t), int((t % 1) * 1e9)
            for p in self.crowd.people:
                q = m.pose.add()
                q.name = p.name
                q.position.x, q.position.y = p.x, p.y
                q.orientation.z, q.orientation.w = math.sin(p.yaw / 2), math.cos(p.yaw / 2)
            self.pub.publish(m)


def get_system():
    return People()
