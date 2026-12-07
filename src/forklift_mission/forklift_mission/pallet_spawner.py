"""팔레트 스포너: 반출로 비워진 구역에 빈 팔레트(다음 세대)를 만들고, 지게차에 자동으로 붙은 것을 바로 뗀다.

배경 (DECISION D-107 환경 검증 규칙)
  규칙 2  DetachableJoint는 대상 모델이 world에 나타나는 순간 자동으로 붙는다
          → 시작할 때 포크 위에 있지 않은 팔레트, 스폰할 때 새 팔레트를 바로 detach
  규칙 3  스폰은 지게차가 멈춘 상태에서 → 움직이는 중이면 거절
  규칙 4  이름은 pallet_<색>_<세대> (zone_poses.yaml의 pallet_name_format, max_generations)

안전장치 (Gazebo 실제 위치 /world/factory/dynamic_pose/info 사용)
  - 새 팔레트 자리가 다른 팔레트·지게차 외곽과 겹치면 거절 (이전 팔레트가 아직 구역에 있을 때 등)
  - 노드를 실행 중에 다시 켜도 안전: 포크 위에 있는 팔레트는 떼지 않고, 색별 세대는 world에 있는 것으로 복원

ROS 인터페이스
  서비스  /forklift/spawn_pallet (factory_interfaces/SpawnPallet)   ← 반출 미션(FetchZone 서버)이 부름
  사용    /world/<world>/create (ros_gz_interfaces/SpawnEntity)    → Gazebo (ros_gz_bridge 서비스)
          /forklift/pallet/<이름>/detach (std_msgs/Empty)          → Gazebo DetachableJoint
          /forklift/pallet/<이름>/state  (std_msgs/String)         ← "attached" / "detached" (바뀔 때만)
          /world/<world>/dynamic_pose/info (gz.msgs.Pose_V)        ← 지게차·팔레트 실제 위치. ROS 브리지를 거치면
                                                                     모델 이름이 빠져서 gz.transport로 직접 구독
  지게차가 멈췄는지는 Gazebo 실제 위치 변화로 계산 (/odom을 구독하지 않음: 30 Hz마다 Python 실행기가 깨어나 CPU를 씀)

  성능 메모 (2026-12-02 측정): use_sim_time:=true면 /clock(물리 스텝마다, 벽시계로 약 690 Hz = 1000 Hz × 실시간 비율)마다 실행기가 깨어나 CPU 116 %.
  이 노드는 컴퓨터 시계(time.monotonic)만 쓰므로 sim time을 켜지 않는다.

직접 불러 보기
  ros2 service call /forklift/spawn_pallet factory_interfaces/srv/SpawnPallet "{color: BLUE}"
"""
import math
import os
import threading
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from factory_interfaces.srv import SpawnPallet
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from ros_gz_interfaces.srv import SpawnEntity
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from gz.transport13 import SubscribeOptions
from std_msgs.msg import Empty, String

# 외곽 크기 (모델 좌표, x 앞): 쿼터 팔레트 600 × 400, 지게차 뒤 −0.5 ~ 포크 끝 +1.1, 폭 0.6 (forklift.urdf.xacro)
PALLET_HALF = (0.30, 0.20)
FORKLIFT_BOX = (-0.50, 1.10, 0.30)   # x 뒤, x 앞, y 반폭
FORK_CENTER_X = 0.80                 # 포크 날 가운데 (base x +0.5 ~ +1.1)
ON_FORK_DIST = 0.35                  # 팔레트 중심이 포크 가운데에서 이 안이면 "포크 위에 있음"


def rect(x, y, yaw, x0, x1, hw):
    """모델 위치·방향 + 모델 좌표 사각형(x0~x1, ±hw) → world 좌표 꼭짓점 4개."""
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * px - s * py, y + s * px + c * py) for px, py in ((x0, -hw), (x1, -hw), (x1, hw), (x0, hw))]


def gap(a, b):
    """볼록 사각형 두 개 사이 간격 [m] (분리축 정리). 겹치면 0 이하."""
    best = -math.inf
    for poly in (a, b):
        for i in range(4):
            (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % 4]
            n = math.hypot(y2 - y1, x1 - x2)
            ax, ay = (y2 - y1) / n, (x1 - x2) / n
            pa = [ax * x + ay * y for x, y in a]
            pb = [ax * x + ay * y for x, y in b]
            best = max(best, min(pb) - max(pa), min(pa) - max(pb))
    return best


class PalletSpawner(Node):

    def __init__(self):
        super().__init__('pallet_spawner')
        gazebo_share = get_package_share_directory('factory_gazebo')
        self.declare_parameter('zone_poses_file', os.path.join(gazebo_share, 'config', 'zone_poses.yaml'))
        self.declare_parameter('pallet_model_file',
                               os.path.join(gazebo_share, 'models', 'quarter_pallet', 'model.sdf'))
        self.declare_parameter('world_name', 'factory')
        self.declare_parameter('robot_name', 'forklift')
        self.declare_parameter('stop_linear', 0.02)       # [m/s] 이보다 느리면 멈춘 것으로 봄
        self.declare_parameter('stop_angular', 0.05)      # [rad/s]
        self.declare_parameter('clearance', 0.02)         # [m] 새 팔레트와 다른 물체 사이 최소 간격 (빨강·초록 구역은 원래 0.04 m 간격)
        self.declare_parameter('attach_timeout', 3.0)     # [s] 스폰 뒤 자동 부착 알림을 기다리는 시간
        self.declare_parameter('detach_timeout', 2.0)     # [s] detach 확인을 기다리는 시간
        self.declare_parameter('startup_timeout', 5.0)    # [s] 시작 정리: 이 시간 동안 답이 없으면 원래 떨어져 있던 것
        p = lambda name: self.get_parameter(name).value  # noqa: E731
        self.robot = p('robot_name')

        with open(p('zone_poses_file')) as f:
            zones = yaml.safe_load(f)
        with open(p('pallet_model_file')) as f:
            self.pallet_sdf = f.read()   # 파일 내용을 그대로 보냄 → Gazebo가 model:// 경로를 찾을 필요 없음

        # 색별 팔레트 이름 목록 [세대 0, 세대 1, ...]과 놓을 자리
        fmt, max_gen = zones['pallet_name_format'], zones['max_generations']
        self.centers = {c: v['center'] for c, v in zones['pallets'].items()}
        self.names = {c: [fmt.format(color=c.lower(), gen=g) for g in range(max_gen)] for c in self.centers}
        self.gen = {c: 0 for c in self.centers}   # 지금 구역에 있는 세대 (시작 정리 때 world 기준으로 다시 정함)

        self.cond = threading.Condition()
        self.state = {n: None for names in self.names.values() for n in names}   # "attached"/"detached"/None
        self.poses = {}           # 모델 이름 → (x, y, yaw), Gazebo 실제 위치
        self.poses_time = None
        self.robot_track = []     # 지게차 위치 기록 [(시각, x, y, yaw)], 속도 계산용 (최근 1초)

        # 콜백 그룹: 서비스 처리 중(기다리는 동안)에도 상태·위치·Gazebo 응답을 받을 수 있게 나눔
        listen = ReentrantCallbackGroup()
        self.detach_pub = {}
        for name in self.state:
            self.detach_pub[name] = self.create_publisher(Empty, f'/forklift/pallet/{name}/detach', 10)
            self.create_subscription(String, f'/forklift/pallet/{name}/state',
                                     lambda msg, n=name: self.on_state(n, msg.data), 10, callback_group=listen)
        # Gazebo 실제 위치: gz.transport로 직접 (초당 10번으로 줄여 받음, 콜백은 gz 스레드에서 옴)
        self.gz_node = GzNode()
        opts = SubscribeOptions()
        opts.msgs_per_sec = 10
        if not self.gz_node.subscribe(Pose_V, f"/world/{p('world_name')}/dynamic_pose/info", self.on_poses, opts):
            self.get_logger().error('Gazebo 위치 토픽 구독 실패')
        self.spawn_client = self.create_client(SpawnEntity, f"/world/{p('world_name')}/create",
                                               callback_group=listen)
        # 스폰은 한 번에 하나씩
        self.create_service(SpawnPallet, '/forklift/spawn_pallet', self.on_spawn,
                            callback_group=MutuallyExclusiveCallbackGroup())

        # 시작 정리: 지게차가 world에 보이면 무엇을 뗄지 정하고(startup_plan), 끝날 때까지 detach를 반복
        self.startup_pending = None    # None = 아직 계획 전, set() = 끝
        self.startup_deadline = None
        self.startup_timer = self.create_timer(0.5, self.startup_tick, callback_group=listen)
        self.get_logger().info(f'팔레트 스포너 시작: {sorted(self.state)} → 지게차가 보이길 기다림')

    # ------------------------------------------------------------------ 받기
    def on_state(self, name, data):
        # 상태 콜백은 여러 스레드에서 동시에 올 수 있음 → 시작 정리 목록도 잠금 안에서 바꾼다
        with self.cond:
            self.state[name] = data
            self.cond.notify_all()
            pending = bool(self.startup_pending) and name in self.startup_pending
            finished_now = False
            if pending and data == 'detached':
                self.startup_pending.discard(name)
                finished_now = not self.startup_pending
        if pending and data == 'attached':          # 지게차가 방금 스폰되며 붙음 → 타이머를 기다리지 않고 바로 뗌
            self.detach_pub[name].publish(Empty())
        elif pending and data == 'detached':
            self.get_logger().info(f'{name} 떼어짐 (시작 정리)')
            if finished_now:
                self.startup_done()

    def on_poses(self, msg):
        poses = {}
        for pose in msg.pose:          # 모델과 링크가 섞여 옴 → 지게차·팔레트 모델 이름만 (모델 위치는 world 기준)
            name = pose.name
            if name == self.robot or name in self.state:
                q = pose.orientation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                poses[name] = (pose.position.x, pose.position.y, yaw)
        if poses:
            now = time.monotonic()
            with self.cond:
                self.poses.update(poses)
                self.poses_time = now
                if self.robot in poses:
                    self.robot_track.append((now, *poses[self.robot]))
                    self.robot_track = [t for t in self.robot_track if now - t[0] <= 1.0]

    # ------------------------------------------------------------------ 시작 정리
    def startup_tick(self):
        """0.5초마다: (1) 지게차가 보이면 정리 계획 (2) 남은 팔레트에 detach를 다시 보냄 (3) 시간이 지나면 끝냄.

        Gazebo는 이미 떨어져 있는 팔레트에 온 detach를 조용히 무시한다("Already detached").
        그래서 startup_timeout 동안 "detached"가 안 오면 원래 떨어져 있던 것으로 본다 (노드만 다시 켠 경우).
        """
        if self.startup_timer is None:     # 시작 정리가 끝난 뒤 남은 호출
            return
        if self.startup_pending is None:
            if not self.startup_plan():
                return
        if not self.startup_pending:
            return
        if time.monotonic() > self.startup_deadline:
            with self.cond:
                left, self.startup_pending = sorted(self.startup_pending), set()
            self.get_logger().info(f'{", ".join(left)}: 답 없음 → 원래 떨어져 있던 것으로 봄')
            self.startup_done()
            return
        for name in list(self.startup_pending):
            self.detach_pub[name].publish(Empty())

    def startup_plan(self):
        """world에 있는 팔레트로 색별 세대를 복원하고, 포크 위가 아닌 팔레트를 뗄 목록에 넣는다."""
        with self.cond:
            poses = dict(self.poses)
        if self.robot not in poses:
            return False
        fx, fy, fyaw = poses[self.robot]
        fork = (fx + FORK_CENTER_X * math.cos(fyaw), fy + FORK_CENTER_X * math.sin(fyaw))
        to_detach, on_fork = set(), []
        for color, names in self.names.items():
            present = [g for g, n in enumerate(names) if n in poses]
            self.gen[color] = max(present, default=0)
            for g in present:
                px, py, _ = poses[names[g]]
                if math.hypot(px - fork[0], py - fork[1]) < ON_FORK_DIST:
                    on_fork.append(names[g])     # 실어 나르는 중 → 떼지 않음
                else:
                    to_detach.add(names[g])
        with self.cond:
            self.startup_pending = to_detach
        self.startup_deadline = time.monotonic() + self.get_parameter('startup_timeout').value
        gens = ', '.join(f'{c} {g}' for c, g in self.gen.items())
        self.get_logger().info(f'지게차 확인. 세대: {gens} / 뗄 것: {sorted(to_detach)}'
                               + (f' / 포크 위라 그대로: {on_fork}' if on_fork else ''))
        if not to_detach:
            self.startup_done()
        return True

    def startup_done(self):
        # cancel()이 아니라 destroy: MultiThreadedExecutor는 취소된 타이머가 남아 있으면 대기 없이 계속 돌아
        # CPU 1코어를 100 % 씀 (2026-12-02 성능 측정에서 발견)
        if self.startup_timer is not None:
            self.destroy_timer(self.startup_timer)
            self.startup_timer = None
        self.get_logger().info('시작 정리 끝 → 스폰 요청 받을 수 있음')

    # ------------------------------------------------------------------ 스폰 서비스
    def on_spawn(self, req, res):
        color = req.color.strip().upper()
        res.success, res.pallet_name = False, ''

        if color not in self.names:
            res.message = f"색 이름이 잘못됨: '{req.color}' (가능: {', '.join(self.names)})"
        elif self.startup_pending is None or self.startup_pending:
            res.message = '시작 정리 중 (지게차에 자동으로 붙은 팔레트를 떼는 중) → 잠시 뒤 다시 요청'
        elif self.gen[color] + 1 >= len(self.names[color]):
            res.message = f'{color} 팔레트 세대를 다 씀 (최대 {len(self.names[color])}개, zone_poses.yaml max_generations)'
        elif (why := self.moving_reason()) or (why := self.blocked_reason(color)):
            res.message = why
        else:
            return self.spawn(color, res)
        self.get_logger().warn(f'스폰 거절: {res.message}')
        return res

    def moving_reason(self):
        """지게차가 멈춰 있으면 None, 아니면 거절 이유 (규칙 3). 최근 0.3초 이상 위치 변화로 속도를 잰다."""
        with self.cond:
            track = list(self.robot_track)
        if not track or time.monotonic() - track[-1][0] > 1.0:
            return '지게차 위치(Gazebo)를 1초 넘게 못 받음 → 멈췄는지 알 수 없음'
        old = next((t for t in track if track[-1][0] - t[0] >= 0.3), None)
        if old is None:
            return '지게차 위치 기록이 아직 짧음 → 잠시 뒤 다시 요청'
        t1, x1, y1, a1 = track[-1]
        dt = t1 - old[0]
        v = math.hypot(x1 - old[1], y1 - old[2]) / dt
        w = abs(math.atan2(math.sin(a1 - old[3]), math.cos(a1 - old[3]))) / dt
        if v > self.get_parameter('stop_linear').value or w > self.get_parameter('stop_angular').value:
            return f'지게차가 움직이는 중 (직진 {v:.2f} m/s, 회전 {w:.2f} rad/s) → 멈춘 뒤 다시 요청'
        return None

    def blocked_reason(self, color):
        """새 팔레트 자리가 비어 있으면 None, 아니면 거절 이유 (다른 팔레트·지게차와 겹침)."""
        with self.cond:
            poses, age = dict(self.poses), (time.monotonic() - self.poses_time if self.poses_time else None)
        if age is None or age > 1.0:
            return 'Gazebo 위치(dynamic_pose)를 1초 넘게 못 받음 → 자리가 비었는지 알 수 없음'
        c = self.centers[color]
        new = rect(c['x'], c['y'], c['yaw'], -PALLET_HALF[0], PALLET_HALF[0], PALLET_HALF[1])
        need = self.get_parameter('clearance').value
        for name, (x, y, yaw) in poses.items():
            if name == self.robot:
                box, what = rect(x, y, yaw, *FORKLIFT_BOX), '지게차'
            else:
                box, what = rect(x, y, yaw, -PALLET_HALF[0], PALLET_HALF[0], PALLET_HALF[1]), name
            g = gap(new, box)
            if g < need:
                return (f'{color} 자리에 {what}이(가) 있음 (간격 {max(g, 0):.2f} m < {need:.2f} m) '
                        f'→ 구역을 벗어난 뒤 다시 요청')
        return None

    def spawn(self, color, res):
        gen = self.gen[color] + 1
        name = self.names[color][gen]
        c = self.centers[color]
        t0 = time.monotonic()

        # 1) Gazebo에 팔레트 만들기
        if not self.spawn_client.wait_for_service(timeout_sec=2.0):
            res.message = 'Gazebo 생성 서비스가 없음 (시뮬레이션·브리지 실행 확인)'
            return res
        spawn_req = SpawnEntity.Request()
        f = spawn_req.entity_factory
        f.name, f.sdf, f.relative_to = name, self.pallet_sdf, 'world'
        f.pose.position.x, f.pose.position.y, f.pose.position.z = float(c['x']), float(c['y']), 0.0
        f.pose.orientation.z, f.pose.orientation.w = math.sin(c['yaw'] / 2), math.cos(c['yaw'] / 2)
        reply = self.call(self.spawn_client, spawn_req, timeout=5.0)
        if reply is None or not reply.success:
            res.message = 'Gazebo가 팔레트 생성에 실패함' if reply else 'Gazebo 생성 서비스 응답 없음 (5초)'
            return res
        self.gen[color] = gen        # 이 이름은 이제 world에 있으므로 다시 쓰지 않음
        res.pallet_name = name

        # 2) 자동으로 붙었다는 알림을 기다렸다가 3) 떼고 확인
        attached = self.wait_state(name, 'attached', self.get_parameter('attach_timeout').value)
        detached = False
        deadline = time.monotonic() + self.get_parameter('detach_timeout').value
        while not detached and time.monotonic() < deadline:
            self.detach_pub[name].publish(Empty())
            detached = self.wait_state(name, 'detached', 0.3)
        elapsed = time.monotonic() - t0

        if detached:
            res.success = True
            res.message = f'{name} 생성 후 떼기 완료 ({elapsed:.2f}초)'
            self.get_logger().info(res.message)
        elif not attached:
            res.message = (f'{name}은 생겼지만 붙이기 플러그인 응답이 없음 → 지게차 URDF에 {name} '
                           f'DetachableJoint가 있는지, 브리지에 state 토픽이 있는지 확인')
            self.get_logger().error(res.message)
        else:
            res.message = f'{name}이 지게차에 붙은 채 떼어지지 않음 → 지게차를 움직이지 말 것'
            self.get_logger().error(res.message)
        return res

    # ------------------------------------------------------------------ 도우미
    def wait_state(self, name, want, timeout):
        with self.cond:
            return self.cond.wait_for(lambda: self.state[name] == want, timeout=timeout)

    def call(self, client, request, timeout):
        """서비스를 부르고 응답을 기다린다 (다른 스레드가 응답 콜백을 처리)."""
        done = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout):
            future.cancel()
            return None
        return future.result()


def main():
    rclpy.init()
    node = PalletSpawner()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
