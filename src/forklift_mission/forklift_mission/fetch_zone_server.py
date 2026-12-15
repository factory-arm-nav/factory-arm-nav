"""반출 미션 서버 (FetchZone): 색 구역의 팔레트를 들어 출고장 빈 칸에 내려놓고 대기점으로 돌아온다.

  액션  /forklift/fetch_zone (factory_interfaces/FetchZone)   ← 업무 화면·에이전트·관제 GUI가 부름
  직접 불러 보기
    ros2 action send_goal /forklift/fetch_zone factory_interfaces/action/FetchZone "{color: RED}" --feedback

단계 (피드백 stage)
  TO_ZONE      Nav2로 구역 진입 직전 위치(zone_poses.yaml pre_dock)까지
  ALIGN        팔레트 중심선에 맞춰 곧게 다가가 포크를 포켓에 넣음 (옆·방향을 계속 바로잡으며 직진)
  LIFT         팔레트 붙이기(DetachableJoint attach) → 포크 0.06 m (붙인 자리에서 고정되므로 팔레트도 6 cm 뜸, D-107 규칙 1)
  LEAVE_ZONE   곧게 후진해 진입 직전 위치로 → 1초 정지 → 빈 팔레트 스폰(/forklift/spawn_pallet, D-107 규칙 3)
  TO_OUTBOUND  Nav2로 출고장 빈 칸 앞(pre_drop_x)까지
  DROP         곧게 들어가 칸 중심에 팔레트를 맞춤 → 포크 내림 → 떼기(detach)
  RETURN       곧게 후진 → Nav2로 대기점
  PAUSED_SAFETY  /safety/stop(사람 가까움)·/e_stop(비상정지)·/cmd_vel_gate/blocked(관문 정지, 안전 모니터 신호 끊김 포함)이면
               그 자리에서 멈추고 기다림.
               Nav2 구간은 목표를 취소했다가 해제되면 같은 목표를 다시 보냄. 멈춘 시간은 시간 초과에서 뺌 (D-119)

실패했을 때 (D-121)
  - ALIGN: 정렬 지점에서 옆 어긋남이 허용(1.5 cm)을 넘으면 옆 보정부터 다시 (최대 align_retries번)
  - 팔레트를 든 뒤 실패·취소되면 그 자리에서 포크를 내리고 팔레트를 뗀다 (다음 미션이 팔레트를 단 채 출발하지 않게)
  - 빈 팔레트가 포크에 붙은 채 남으면 떼기를 다시 해 보고, 그래도 안 되면 미션을 멈춘다 (끌고 가지 않게)
  - 요청 두 개가 거의 동시에 와도 하나만 받는다 (목표를 받을 때 잠금)

단순화 (DECISION D-116)
  ALIGN·DROP의 직진 정렬은 Gazebo 실제 위치(팔레트·지게차)를 쓴다. 포크와 팔레트 포켓 사이 여유가 옆으로 ±25 mm인데
  AMCL 위치 추정 오차는 평균 약 11 cm라 그대로는 포크가 포켓에 못 들어간다. 실제 지게차는 포켓을 찾는 센서로 맞춘다.
  Nav2 이동(TO_ZONE·TO_OUTBOUND·RETURN)은 AMCL 위치로 한다.

성능: ROS 시뮬레이션 시간(/clock 구독)을 쓰지 않는다. Gazebo 위치는 gz.transport로 10 Hz 직접 받는다.
시간 초과: 직진·회전은 Gazebo 위치 메시지에 들어 있는 시뮬레이션 시각으로 잰다 (sim_now). 벽시계로 재면 PC가 바빠
  시뮬레이션이 느려질 때(실시간 비율 0.34) 1.7 m 직진이 시간 초과로 실패함 (2026-12-07). 그 밖의 대기는 벽시계.
"""
import math
import os
import threading
import time

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from factory_interfaces.action import FetchZone
from factory_interfaces.msg import Inventory
from factory_interfaces.srv import SpawnPallet
from geometry_msgs.msg import PoseStamped, Twist
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from gz.transport13 import SubscribeOptions
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Empty, Float64, String

STAGES = ['TO_ZONE', 'ALIGN', 'LIFT', 'LEAVE_ZONE', 'TO_OUTBOUND', 'DROP', 'RETURN']
COLORS = ['BLUE', 'RED', 'GREEN', 'YELLOW']      # Inventory.counts 순서
FORK_CENTER_X = 0.80        # base_link에서 포크 날 가운데까지 (포크 x +0.5 ~ +1.1) = 팔레트 중심이 올 자리
PALLET_HALF_LEN = 0.30      # 진입 방향 팔레트 반 길이
FORK_TIP_X = 1.10
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


class Aborted(Exception):
    """미션을 멈춰야 할 때 (실패·취소). 메시지는 화면 표시용 한국어."""


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class FetchZoneServer(Node):
    def __init__(self):
        super().__init__('fetch_zone_server')
        gz_share = get_package_share_directory('factory_gazebo')
        self.declare_parameter('zone_poses_file', os.path.join(gz_share, 'config', 'zone_poses.yaml'))
        self.declare_parameter('world_name', 'factory')
        self.declare_parameter('robot_name', 'forklift')
        # 직진 속도 (2026-12-02 단축: 0.12 / 0.06 / 0.15 → 0.25 / 0.10 / 0.30, 반출 1회 약 134초가 너무 길어서)
        self.declare_parameter('approach_speed', 0.35)    # [m/s] 팔레트·출고장 칸으로 직진할 때 (0.25 → 0.35, 2026-12-16)
        self.declare_parameter('insert_speed', 0.10)      # [m/s] 포크를 포켓에 넣을 때 (옆 여유 ±25 mm라 조심)
        self.declare_parameter('reverse_speed', 0.30)     # [m/s] 후진. 카메라가 뒤를 못 보고 이 명령은 collision_monitor도 안 거치므로 올리지 않음
        # [m] 팔레트를 들 때 포크 높이. 붙이기(attach)가 그 자리에서 고정하므로 팔레트도 포크만큼 뜬다
        # (0.12로 했더니 팔레트가 11 cm 뜸, 2026-12-02) → 6 cm면 바닥에서 충분히 떨어지고 덜 흔들림
        self.declare_parameter('lift_up', 0.06)
        self.declare_parameter('staging_gap', 0.5)        # [m] 포크 끝이 팔레트 앞면에서 이만큼 떨어진 곳에서 정렬 확인
        self.declare_parameter('align_tolerance', 0.015)  # [m] 포크를 넣기 전 옆 어긋남 허용
        self.declare_parameter('align_retries', 2)        # 정렬 지점에서 어긋났을 때 옆 보정을 다시 하는 횟수
        self.declare_parameter('nav_timeout', 240.0)      # [s] Nav2 한 구간
        p = lambda n: self.get_parameter(n).value          # noqa: E731
        self.p = p
        with open(p('zone_poses_file')) as f:
            self.zone = yaml.safe_load(f)
        self.robot = p('robot_name')
        gens = self.zone.get('max_generations', 2)
        fmt = self.zone.get('pallet_name_format', 'pallet_{color}_{gen}')
        self.pallet_names = [fmt.format(color=c.lower(), gen=g) for c in COLORS for g in range(gens)]

        cb = ReentrantCallbackGroup()
        self.lock = threading.Lock()
        self.poses = {}               # Gazebo 실제 위치: 이름 → (x, y, yaw)
        self.poses_time = 0.0
        self.sim_t = 0.0              # 마지막 Gazebo 위치 메시지의 시뮬레이션 시각 [s]
        self.lift_pos = None
        self.pallet_state = {}        # 이름 → "attached" / "detached"
        self.inventory = None
        self.busy = False
        self.busy_lock = threading.Lock()    # 목표 받기(on_goal)와 끝내기 사이에서 busy를 지킴
        self.carrying = None                 # 지금 포크에 붙어 있을 수 있는 팔레트 이름 (실패하면 내려놓을 대상)
        # 안전 정지·비상정지·관문 정지(안전 모니터 신호 끊김 포함, D-121) — 하나라도 켜지면 멈춤
        self.halt = {'safety': False, 'e_stop': False, 'gate': False}
        self.stage = None

        # 직진 동작 속도 명령 → twist_mux(우선순위 20) → cmd_vel_gate → Gazebo (D-119)
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel_mission', 10)
        self.lift_pub = self.create_publisher(Float64, '/forklift/lift_cmd', 10)
        self.attach_pub = {n: self.create_publisher(Empty, f'/forklift/pallet/{n}/attach', 10) for n in self.pallet_names}
        self.detach_pub = {n: self.create_publisher(Empty, f'/forklift/pallet/{n}/detach', 10) for n in self.pallet_names}
        for n in self.pallet_names:
            self.create_subscription(String, f'/forklift/pallet/{n}/state',
                                     lambda m, n=n: self._set_state(n, m.data), 10, callback_group=cb)
        self.create_subscription(JointState, 'joint_states', self._on_joints, 10, callback_group=cb)
        self.create_subscription(Inventory, '/inventory', lambda m: setattr(self, 'inventory', m), 10, callback_group=cb)
        self.create_subscription(Bool, '/safety/stop', lambda m: self.halt.__setitem__('safety', m.data), LATCHED,
                                 callback_group=cb)
        self.create_subscription(Bool, '/e_stop', lambda m: self.halt.__setitem__('e_stop', m.data), LATCHED,
                                 callback_group=cb)
        self.create_subscription(Bool, '/cmd_vel_gate/blocked', lambda m: self.halt.__setitem__('gate', m.data),
                                 LATCHED, callback_group=cb)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=cb)
        self.spawn_cli = self.create_client(SpawnPallet, '/forklift/spawn_pallet', callback_group=cb)

        self.gz = GzNode()
        opts = SubscribeOptions()
        opts.msgs_per_sec = 20
        if not self.gz.subscribe(Pose_V, f"/world/{p('world_name')}/dynamic_pose/info", self._on_poses, opts):
            self.get_logger().error('Gazebo 위치 토픽 구독 실패')

        self.server = ActionServer(self, FetchZone, '/forklift/fetch_zone', execute_callback=self.execute,
                                   goal_callback=self.on_goal, cancel_callback=lambda _g: CancelResponse.ACCEPT,
                                   callback_group=cb)
        self.get_logger().info('반출 미션 서버 시작: /forklift/fetch_zone')

    # ------------------------------------------------------------------ 받기
    def _set_state(self, name, data):
        with self.lock:
            self.pallet_state[name] = data

    def _on_joints(self, msg):
        if 'lift_joint' in msg.name:
            self.lift_pos = msg.position[msg.name.index('lift_joint')]

    def _on_poses(self, msg):
        poses = {}
        for pose in msg.pose:
            if pose.name == self.robot or pose.name.startswith('pallet_'):
                q = pose.orientation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                poses[pose.name] = (pose.position.x, pose.position.y, yaw)
        if poses:
            with self.lock:
                self.poses.update(poses)
                self.poses_time = time.monotonic()
                self.sim_t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9

    def sim_now(self):
        with self.lock:
            return self.sim_t

    def pause_if_halted(self):
        """wait_while_halted와 같지만, 멈춰 있던 동안의 시뮬레이션 시간[s]을 돌려줌 (직진·회전 시간 초과에서 뺌)."""
        s0 = self.sim_now()
        return self.sim_now() - s0 if self.wait_while_halted() else 0.0

    def pose(self, name):
        with self.lock:
            if time.monotonic() - self.poses_time > 2.0:
                raise Aborted('Gazebo 위치를 2초 넘게 못 받음')
            if name not in self.poses:
                raise Aborted(f'{name} 위치를 모름')
            return self.poses[name]

    # ------------------------------------------------------------------ 목표 받기
    def on_goal(self, goal):
        if goal.color not in COLORS:
            self.get_logger().warn(f'거절: 모르는 색 {goal.color!r}')
            return GoalResponse.REJECT
        # 받는 순간 busy를 켠다. execute에서 켜면 거의 동시에 온 두 요청이 둘 다 받아질 수 있음
        with self.busy_lock:
            if self.busy:
                self.get_logger().warn('거절: 다른 반출 미션 진행 중')
                return GoalResponse.REJECT
            self.busy = True
        return GoalResponse.ACCEPT

    # ------------------------------------------------------------------ 미션
    def execute(self, gh):
        color = gh.request.color
        result = FetchZone.Result()
        self.gh = gh
        self.stage = None
        t0 = time.monotonic()
        try:
            self.run(color, gh)
            result.success = True
            result.delivered_count = self._count(color)
            gh.succeed()
            self.get_logger().info(f'{color} 반출 완료 ({time.monotonic() - t0:.0f}초)')
        except Aborted as e:
            self.stop()
            result.success = False
            result.error = str(e)
            self.get_logger().error(f'{color} 반출 중단: {e}')
            if self.carrying:
                result.error += ' / ' + self.put_down_here()
            if gh.is_cancel_requested:
                gh.canceled()
            else:
                gh.abort()
        finally:
            self.busy = False
        return result

    def run(self, color, gh):
        z = self.zone['pallets'][color]
        pre = z['pre_dock']
        pallet = self.pallet_in_zone(color)
        slot_i, slot = self.free_slot()
        self.get_logger().info(f'{color} 반출 시작: {pallet} → 출고장 O{slot_i + 1}')
        heading = pre['yaw']

        # 1) 구역 진입 직전까지
        self.feedback('TO_ZONE')
        self.set_lift(0.0, wait=False)
        self.nav_to(pre['x'], pre['y'], heading, f'{color} 진입 직전')

        # 2) 정렬 → 포크 넣기 (팔레트 실제 위치 기준)
        self.feedback('ALIGN')
        self.set_lift(0.0)
        px, py, _ = self.pose(pallet)
        hx, hy = math.cos(heading), math.sin(heading)
        # Nav2 도착 오차(옆으로 10 ~ 20 cm)는 직진하며 바로잡기엔 거리가 짧을 수 있음 (빨강·초록은 5 cm뿐)
        # → 진입 직전 위치(회전 여유가 있게 정한 곳)에서 비스듬히 후진해 중심선에 올라탄 뒤 들어감
        stage_d = FORK_CENTER_X + PALLET_HALF_LEN + (FORK_TIP_X - FORK_CENTER_X) + self.p('staging_gap')
        retries = self.p('align_retries')
        for attempt in range(retries + 1):
            self.correct_lateral(px, py, heading)
            self.drive_line(px - stage_d * hx, py - stage_d * hy, heading, self.p('approach_speed'), '정렬 지점')
            lat = self.lateral_error(px, py, heading)
            tol = self.p('align_tolerance')
            if abs(lat) <= tol:
                break
            # 정렬 중 안전 정지로 멈췄다 다시 가면 옆으로 어긋날 수 있음 → 바로 실패하지 않고 옆 보정부터 다시
            if attempt == retries:
                raise Aborted(f'포크를 넣기 전 옆 어긋남 {lat * 100:.1f} cm (허용 {tol * 100:.1f} cm, '
                              f'다시 맞추기 {retries}번 해도 안 됨)')
            self.get_logger().warn(f'정렬 지점에서 옆 어긋남 {lat * 100:.1f} cm (허용 {tol * 100:.1f} cm) '
                                   f'→ 옆 보정 다시 ({attempt + 1}/{retries})')
        self.drive_line(px - FORK_CENTER_X * hx, py - FORK_CENTER_X * hy, heading, self.p('insert_speed'), '포크 넣기')

        # 3) 붙이고 들기
        self.feedback('LIFT')
        self.carrying = pallet          # 붙이기 확인 전에 표시: 확인 도중 실패해도 실제로는 붙었을 수 있음
        self.attach(pallet)
        self.set_lift(self.p('lift_up'))

        # 4) 구역 벗어나기 → 멈춤 → 빈 팔레트 스폰
        self.feedback('LEAVE_ZONE')
        self.drive_line(pre['x'], pre['y'], heading, self.p('reverse_speed'), '후진')
        self.stop()
        time.sleep(1.0)      # 스포너는 최근 1초 위치 변화로 '멈춤'을 판단함
        self.spawn_empty(color)

        # 5) 출고장 칸 앞까지 (출고장은 −x 방향으로 들어감)
        self.feedback('TO_OUTBOUND')
        ob = self.zone['outbound']
        drop_heading = ob['pre_drop_yaw']
        self.nav_to(ob['pre_drop_x'], slot['y'], drop_heading, f'출고장 O{slot_i + 1} 앞')

        # 6) 들어가서 내려놓기
        self.feedback('DROP')
        dx, dy = math.cos(drop_heading), math.sin(drop_heading)
        # Nav2 도착 오차(옆으로 10 ~ 20 cm)를 들어가면서 고치면 꺾인 채로 놓임 (11°, 옆 7.5 cm, 2026-12-16) → 먼저 중심선에 맞춤
        self.correct_lateral(slot['x'], slot['y'], drop_heading)
        self.rotate_to(drop_heading)
        self.drive_line(slot['x'] - FORK_CENTER_X * dx, slot['y'] - FORK_CENTER_X * dy, drop_heading,
                        self.p('approach_speed'), '출고장 칸')
        self.set_lift(0.0)
        self.detach(pallet)
        self.carrying = None

        # 7) 빠져나와 대기점으로
        self.feedback('RETURN')
        self.drive_line(ob['pre_drop_x'], slot['y'], drop_heading, self.p('reverse_speed'), '후진')
        sb = self.zone['standby']
        self.nav_to(sb['x'], sb['y'], sb['yaw'], '대기점')
        self.feedback('RETURN', done=True)

    # ------------------------------------------------------------------ 판단
    def pallet_in_zone(self, color):
        c = self.zone['pallets'][color]['center']
        best = None
        for name in self.pallet_names:
            if not name.startswith(f'pallet_{color.lower()}_'):
                continue
            with self.lock:
                if name not in self.poses:
                    continue
                x, y, _ = self.poses[name]
            d = math.hypot(x - c['x'], y - c['y'])
            if d < 0.15 and (best is None or d < best[1]):
                best = (name, d)
        if best is None:
            raise Aborted(f'{color} 구역에 팔레트가 없음')
        return best[0]

    def free_slot(self):
        for i, s in enumerate(self.zone['outbound']['slots']):
            with self.lock:
                taken = any(math.hypot(x - s['x'], y - s['y']) < 0.35
                            for n, (x, y, _) in self.poses.items() if n.startswith('pallet_'))
            if not taken:
                return i, s
        raise Aborted('출고장 빈 칸이 없음')

    def lateral_error(self, px, py, heading):
        """지게차 중심이 팔레트 중심선(진입 방향)에서 옆으로 벗어난 거리 [m] (+ = 왼쪽)."""
        rx, ry, _ = self.pose(self.robot)
        return -math.sin(heading) * (rx - px) + math.cos(heading) * (ry - py)

    def _count(self, color):
        inv = self.inventory
        return int(inv.counts[COLORS.index(color)]) if inv is not None else 0

    # ------------------------------------------------------------------ 움직이기
    def feedback(self, stage, done=False):
        fb = FetchZone.Feedback()
        fb.stage = stage
        base = self.stage if stage == 'PAUSED_SAFETY' else stage        # 멈춘 동안은 멈추기 전 단계의 진행률
        fb.progress = 1.0 if done else (STAGES.index(base) / len(STAGES) if base in STAGES else 0.0)
        self.gh.publish_feedback(fb)
        if stage != 'PAUSED_SAFETY':
            self.stage = stage
        if not done:
            self.get_logger().info(f'단계: {stage}')

    def halted(self):
        return any(self.halt.values())

    def wait_while_halted(self):
        """안전 정지·비상정지가 켜져 있으면 풀릴 때까지 기다린다. 기다린 시간[s]을 돌려줌 (시간 초과 계산에서 뺌).
        속도 0은 cmd_vel_gate가 보내므로 여기서는 미션 쪽 명령만 멈춘다."""
        if not self.halted():
            return 0.0
        t0 = time.monotonic()
        why = '비상정지' if self.halt['e_stop'] else '사람 가까움' if self.halt['safety'] else '안전 모니터 신호 끊김'
        self.get_logger().warn(f'{why} → 일시 정지 ({self.stage} 중)')
        resume = self.stage
        self.feedback('PAUSED_SAFETY')
        self.stop()
        while self.halted():
            self.check_cancel()
            time.sleep(0.1)
        waited = time.monotonic() - t0
        self.get_logger().info(f'해제 → {resume} 이어서 ({waited:.1f}초 멈춤)')
        if resume:
            self.feedback(resume)
        return waited

    def check_cancel(self):
        if self.gh.is_cancel_requested:
            raise Aborted('취소됨')

    def stop(self):
        for _ in range(3):
            self.cmd_pub.publish(Twist())
            time.sleep(0.03)

    def drive_line(self, tx, ty, heading, speed, what, timeout=None):
        """목표점(tx, ty)까지 heading 방향 직선을 따라 앞·뒤로 움직인다. 옆 어긋남·방향을 계속 바로잡는다.
        목표가 앞에 있으면 전진, 뒤에 있으면 후진 (지게차는 계속 heading을 바라봄)."""
        hx, hy = math.cos(heading), math.sin(heading)
        rx, ry, _ = self.pose(self.robot)
        dist0 = abs((tx - rx) * hx + (ty - ry) * hy)
        timeout = timeout or (dist0 / max(speed, 0.02) * 2.5 + 10.0)     # 시뮬레이션 시간 [s]
        t0 = self.sim_now()
        while True:
            self.check_cancel()
            t0 += self.pause_if_halted()
            rx, ry, ryaw = self.pose(self.robot)
            along = (tx - rx) * hx + (ty - ry) * hy               # + = 목표가 앞
            lat = -hy * (rx - tx) + hx * (ry - ty)                # + = 선 왼쪽에 있음
            dyaw = wrap(ryaw - heading)
            if abs(along) < 0.008:
                break
            if self.sim_now() - t0 > timeout:
                raise Aborted(f'{what}: 시뮬레이션 시간 {timeout:.0f}초 안에 못 감 (남은 거리 {along:.2f} m)')
            v = math.copysign(min(speed, 0.6 * abs(along) + 0.015), along)
            # 옆으로 벗어나면 선 쪽으로 머리를 돌리고(뒤로 갈 땐 반대), 방향 오차를 줄임
            want = -math.copysign(1.0, v) * max(-0.35, min(0.35, 2.5 * lat))
            w = max(-0.5, min(0.5, -2.0 * (dyaw - want)))
            t = Twist()
            t.linear.x, t.angular.z = v, w
            self.cmd_pub.publish(t)
            time.sleep(0.05)
        self.stop()

    def rotate_to(self, yaw, timeout=20.0):
        """제자리에서 yaw 방향으로 돈다 (차동구동). 시간 초과는 시뮬레이션 시간."""
        t0 = self.sim_now()
        while True:
            self.check_cancel()
            t0 += self.pause_if_halted()
            err = wrap(yaw - self.pose(self.robot)[2])
            if abs(err) < 0.01:
                break
            if self.sim_now() - t0 > timeout:
                raise Aborted(f'제자리 회전 {math.degrees(yaw):.0f}°를 {timeout:.0f}초 안에 못 함')
            t = Twist()
            t.angular.z = max(-0.5, min(0.5, 1.5 * err + math.copysign(0.05, err)))
            self.cmd_pub.publish(t)
            time.sleep(0.05)
        self.stop()

    def correct_lateral(self, px, py, heading, tries=3):
        """팔레트 중심선에서 옆으로 벗어났으면 비스듬히(최대 약 30°) 후진해 선 위로 올라간 뒤 heading으로 돈다.
        후진이라 팔레트에서 멀어지는 쪽으로만 움직인다."""
        hx, hy = math.cos(heading), math.sin(heading)
        for _ in range(tries):
            lat = self.lateral_error(px, py, heading)
            if abs(lat) <= self.p('align_tolerance') * 0.7:
                break
            rx, ry, _ = self.pose(self.robot)
            back = max(0.30, 1.8 * abs(lat))                       # 비스듬한 정도: atan(lat / back) ≤ 약 30°
            along = (rx - px) * hx + (ry - py) * hy                # 팔레트 중심 기준 지금 위치(진입 방향 성분)
            tx, ty = px + (along - back) * hx, py + (along - back) * hy     # 선 위, 지금보다 back만큼 뒤
            face = math.atan2(ry - ty, rx - tx)                    # 목표점에서 지금 위치를 보는 방향 = 후진할 때 바라볼 방향
            self.get_logger().info(f'옆 어긋남 {lat * 100:.1f} cm → {math.degrees(wrap(face - heading)):+.0f}° 비스듬히 {math.hypot(rx - tx, ry - ty):.2f} m 후진')
            self.rotate_to(face)
            self.drive_line(tx, ty, face, self.p('reverse_speed'), '비스듬히 후진')
            self.rotate_to(heading)

    def set_lift(self, h, wait=True, timeout=10.0):
        t0 = time.monotonic()
        while True:
            self.lift_pub.publish(Float64(data=float(h)))
            if not wait:
                return
            # 팔레트를 실으면 무게 때문에 위치 제어가 1 cm쯤 처진다 (0.12 명령 → 0.108) → 2 cm까지 도착으로 봄
            if self.lift_pos is not None and abs(self.lift_pos - h) < 0.02:
                return
            if time.monotonic() - t0 > timeout:
                raise Aborted(f'포크가 {h:.2f} m에 못 감 (지금 {self.lift_pos})')
            self.check_cancel()
            time.sleep(0.1)

    def _wait_state(self, name, want, pub, timeout=3.0):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            pub.publish(Empty())
            with self.lock:
                if self.pallet_state.get(name) == want:
                    return
            time.sleep(0.2)
        raise Aborted(f'{name} {"붙이기" if want == "attached" else "떼기"} 확인 못 함')

    def attach(self, name):
        self._wait_state(name, 'attached', self.attach_pub[name])

    def detach(self, name):
        self._wait_state(name, 'detached', self.detach_pub[name])

    def spawn_empty(self, color):
        if not self.spawn_cli.wait_for_service(timeout_sec=3.0):
            self.get_logger().warn('팔레트 스포너가 없어 빈 팔레트를 못 만듦 (미션은 계속)')
            return
        fut = self.spawn_cli.call_async(SpawnPallet.Request(color=color))
        t0 = time.monotonic()
        while not fut.done() and time.monotonic() - t0 < 15.0:
            time.sleep(0.1)
        res = fut.result() if fut.done() else None
        if res is not None and res.success:
            self.get_logger().info(f'빈 팔레트 스폰: {res.pallet_name}')
            return
        name = res.pallet_name if res is not None else ''
        with self.lock:
            stuck = bool(name) and self.pallet_state.get(name) == 'attached'
        if not stuck:
            # 스폰 자체를 못 함(거절·응답 없음) → 들고 있는 팔레트는 그대로 옮기면 됨
            self.get_logger().warn(f'빈 팔레트 스폰 실패: {res.message if res else "응답 없음"} (미션은 계속)')
            return
        # 새 팔레트가 생겼는데 포크에 붙은 채 남음 → 이대로 출발하면 새 팔레트를 끌고 감. 떼기를 다시 해 본다
        self.get_logger().warn(f'{name}이 포크에 붙은 채 남음 → 떼기 다시 시도')
        try:
            self._wait_state(name, 'detached', self.detach_pub[name], timeout=5.0)
        except Aborted:
            raise Aborted(f'새 빈 팔레트 {name}이 포크에 붙은 채 떨어지지 않음 → 끌고 가지 않도록 멈춤')
        self.get_logger().info(f'{name} 다시 떼기 성공 → 계속')

    def put_down_here(self):
        """실패·취소로 미션이 끝날 때 포크에 팔레트가 있으면 그 자리에서 내리고 뗀다 (D-121).
        취소 요청이 있어도 해야 하므로 check_cancel을 부르지 않는다. 주행은 하지 않고 포크만 움직인다.
        돌려주는 글은 결과(error)에 덧붙인다."""
        name = self.carrying
        self.get_logger().warn(f'{name}을 든 채 미션이 끝남 → 이 자리에서 포크를 내리고 뗌')
        t0 = time.monotonic()
        while time.monotonic() - t0 < 10.0:
            self.lift_pub.publish(Float64(data=0.0))
            if self.lift_pos is not None and abs(self.lift_pos) < 0.02:
                break
            time.sleep(0.1)
        t0 = time.monotonic()
        ok = False
        while time.monotonic() - t0 < 3.0:
            self.detach_pub[name].publish(Empty())
            with self.lock:
                ok = self.pallet_state.get(name) == 'detached'
            if ok:
                break
            time.sleep(0.2)
        try:
            x, y, _ = self.pose(name)
            where = f' ({x:.2f}, {y:.2f})'
        except Aborted:
            where = ''
        if ok:
            self.carrying = None
            msg = f'{name}을 이 자리{where}에 내려놓음 — 치운 뒤 다시 반출'
            self.get_logger().warn(msg)
        else:
            msg = f'{name} 떼기 확인 못 함 — 포크에 붙어 있을 수 있음, 확인 필요'
            self.get_logger().error(msg)
        return msg

    def nav_to(self, x, y, yaw, what):
        """Nav2로 (x, y, yaw)까지. 안전 정지·비상정지가 켜지면 목표를 취소하고 기다렸다가 같은 목표를 다시 보낸다
        (Nav2는 멈춘 채 10초가 지나면 '진행 없음'으로 실패하고 복구 동작을 하므로 그냥 두지 않음)."""
        if not self.nav.wait_for_server(timeout_sec=10.0):
            raise Aborted('Nav2 주행 서버가 없음')
        goal = NavigateToPose.Goal()
        ps = PoseStamped()
        ps.header.frame_id = 'map'
        ps.pose.position.x, ps.pose.position.y = float(x), float(y)
        ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        goal.pose = ps
        t0 = time.monotonic()
        while True:
            t0 += self.wait_while_halted()
            # 처음 보낼 때와 안전 정지 뒤 다시 보낼 때 모두:
            # 목표 바로 옆이면 Nav2를 부르지 않는다: 출발점 ≈ 목표면 경로 계획이 빈 경로를 내서 실패하고
            # ("plan has 0 poses", 2026-12-02 노랑 출고장 앞), 방향만 다르면 RPP가 제자리 회전 중 "앞에 충돌"로
            # 실패함 (2026-12-07 파랑: 실패한 미션 뒤 진입 직전 8 cm·36° 어긋난 채 다음 미션 시작). 방향만 맞춘다
            rx, ry, _ = self.pose(self.robot)
            if math.hypot(rx - x, ry - y) < 0.35:
                self.get_logger().info(f'{what}: 이미 목표 {math.hypot(rx - x, ry - y) * 100:.0f} cm 앞 → 방향만 맞춤')
                self.rotate_to(yaw)
                return
            send = self.nav.send_goal_async(goal)
            ts = time.monotonic()
            while not send.done():
                if time.monotonic() - ts > 10.0:
                    raise Aborted(f'{what}: Nav2가 목표를 받지 않음')
                time.sleep(0.05)
            handle = send.result()
            if not handle.accepted:
                raise Aborted(f'{what}: Nav2가 목표를 거절함')
            res = handle.get_result_async()
            paused = False
            while not res.done():
                if self.gh.is_cancel_requested or time.monotonic() - t0 > self.p('nav_timeout'):
                    handle.cancel_goal_async()
                    time.sleep(0.5)
                    raise Aborted('취소됨' if self.gh.is_cancel_requested else f'{what}: Nav2 시간 초과')
                if self.halted():
                    handle.cancel_goal_async()          # 멈춘 동안 Nav2가 복구 동작을 하지 않게
                    ts = time.monotonic()
                    while not res.done() and time.monotonic() - ts < 3.0:
                        time.sleep(0.05)
                    paused = True
                    break
                time.sleep(0.1)
            if paused:
                continue                                # 기다렸다가 같은 목표를 다시 보냄
            if res.result().status != GoalStatus.STATUS_SUCCEEDED:
                raise Aborted(f'{what}: Nav2 주행 실패 (상태 {res.result().status})')
            return


def main():
    rclpy.init()
    node = FetchZoneServer()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
