"""인터록 (DECISION D-114, D-122): 지게차가 통로에서 작업 중이면 그 통로의 팔레트에 팔이 놓지 않게 알린다.

  /world/<world>/dynamic_pose/info (Gazebo 실제 위치) ──▶ [이 노드] ──▶ /forklift/interlock (factory_interfaces/Interlock)
                                                                          → 분류 관리자(팔이 놓을 칸 고를 때), 관제 GUI(지도 표시)

판단 (반출 미션 중인지와 상관없이 지게차 위치만 본다 → 사람이 GUI로 몰고 가도 막힘)
  1) 지게차 외곽(base_link 기준 x −0.5 ~ +1.1, y ±0.3)과 팔레트 구역(600 × 400, zone_poses.yaml center)의
     간격 < interlock_distance(1.0 m)인 팔레트를 찾는다
     1.0 m = 팔이 놓으려고 내려오는 동안(약 3초) 지게차가 0.3 m/s(직진 동작 최고)로 0.9 m 더 올 수 있는 거리 + 여유
     → 반출 미션에서는 정렬 지점(포크 끝이 팔레트 앞면 0.5 m 앞)에 오기 전에 막힌다
  2) 그중 **가장 가까운** 팔레트의 통로(zone_poses.yaml aisle) 하나를 통째로 막는다: 좌 → 파랑, 우 → 노랑, 뒤 → 빨강·초록 (D-114)
     가까운 팔레트를 모두 막지 않는 이유: 팔레트가 팔 주위에 촘촘해서(간격 0.04 ~ 0.7 m) 포크를 넣으면 네 팔레트가 전부
     1.0 m 안에 들어와 분류가 통째로 멈춤 (빨강에 포크를 끝까지 넣으면 파랑 0.15 m, 노랑 0.27 m). D-114는 통로 단위로 정했음
  3) 이미 막힌 통로는 그 통로 팔레트와의 간격이 release_distance(1.5 m)를 넘어야 조건이 없어진 것으로 본다 (히스테리시스)
     이유: 반출 ALIGN 단계에서 지게차가 정렬하려고 뒤로 물러나며 간격이 0.99 m까지 벌어져, 1.0 m 하나로만 보면
     작업 도중 약 0.4초 풀렸다 다시 막혔음 (2026-12-09 빨강 반출 시험). 0.99 m → 1.5 m 여유 0.5 m
  4) 조건이 release_time(1.0초) 동안 없으면 푼다 (경계에서 깜빡이지 않게)
  5) 지게차 위치를 1초 넘게 모르면 전부 막는다 ("센서가 없으면 멈춤", pose_ok = false)

단순화: 시뮬레이션이라 Gazebo 실제 위치를 쓴다 (D-116과 같은 이유). 실제라면 AMCL 위치 + 추정 오차(약 0.1 m)만큼 거리를 늘림.
성능: 시뮬레이션 시간을 쓰지 않는다(time.monotonic). 판단은 5 Hz, 보내기는 바뀔 때 + 2 Hz.
"""
import math
import os
import threading
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from factory_interfaces.msg import Interlock
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from gz.transport13 import SubscribeOptions
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from forklift_mission.pallet_spawner import FORKLIFT_BOX, PALLET_HALF, gap, rect

COLORS = ['BLUE', 'RED', 'GREEN', 'YELLOW']           # Inventory·Interlock 순서
KR = {'BLUE': '파랑', 'RED': '빨강', 'GREEN': '초록', 'YELLOW': '노랑'}
AISLE_KR = {'left': '좌', 'right': '우', 'back': '뒤'}
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


def decide(robot, zones, distance, held=(), release_distance=None):
    """robot: (x, y, yaw) 또는 None, zones: {색: (cx, cy, cyaw, aisle)}.
    held: 지금 막혀 있는 색들 → 그 통로는 release_distance 안이면 계속 조건이 걸린 것으로 본다.
    돌려줌: (조건이 걸린 색 집합, 색별 간격 dict, 이유 글). 시험하기 쉽게 ROS와 분리."""
    if robot is None:
        return set(COLORS), {c: -1.0 for c in COLORS}, '지게차 위치 모름 → 전부 막음'
    box = rect(robot[0], robot[1], robot[2], *FORKLIFT_BOX)
    gaps = {}
    for c, (cx, cy, cyaw, _aisle) in zones.items():
        gaps[c] = max(0.0, gap(box, rect(cx, cy, cyaw, -PALLET_HALF[0], PALLET_HALF[0], PALLET_HALF[1])))
    aisle_of = lambda c: zones[c][3]                            # noqa: E731
    near = {}                                                   # 통로 → (가장 가까운 색, 간격)
    closest = min(COLORS, key=lambda c: gaps[c])
    if gaps[closest] < distance:
        near[aisle_of(closest)] = closest
    if release_distance is not None:
        for a in {aisle_of(c) for c in held}:
            c = min((c for c in COLORS if aisle_of(c) == a), key=lambda c: gaps[c])
            if gaps[c] < release_distance:
                near.setdefault(a, c)
    if not near:
        return set(), gaps, ''
    blocked = {c for c in COLORS if aisle_of(c) in near}
    why = ', '.join(f'{AISLE_KR.get(a, a)} 통로 작업 중 ({KR[c]} 팔레트까지 {gaps[c]:.2f} m)' for a, c in near.items())
    return blocked, gaps, why


class InterlockNode(Node):
    def __init__(self):
        super().__init__('forklift_interlock')
        share = get_package_share_directory('factory_gazebo')
        self.declare_parameter('zone_poses_file', os.path.join(share, 'config', 'zone_poses.yaml'))
        self.declare_parameter('world_name', 'factory')
        self.declare_parameter('robot_name', 'forklift')
        self.declare_parameter('interlock_distance', 1.0)    # [m] 지게차 외곽 ~ 팔레트 간격이 이보다 작으면 막음
        self.declare_parameter('release_distance', 1.5)     # [m] 막힌 통로는 이보다 멀어져야 풀기 시작
        self.declare_parameter('release_time', 1.0)          # [s] 조건이 이만큼 없으면 풂
        self.declare_parameter('pose_timeout', 1.0)          # [s] 위치를 이만큼 못 받으면 전부 막음
        self.p = lambda n: self.get_parameter(n).value       # noqa: E731
        with open(self.p('zone_poses_file')) as f:
            z = yaml.safe_load(f)['pallets']
        self.zones = {c: (z[c]['center']['x'], z[c]['center']['y'], z[c]['center']['yaw'], z[c]['aisle']) for c in COLORS}
        self.robot_name = self.p('robot_name')

        self.lock = threading.Lock()
        self.robot = None
        self.robot_t = 0.0
        self.last_hit = {c: -math.inf for c in COLORS}        # 색별로 마지막으로 조건이 걸린 시각
        self.state = None                                     # 마지막으로 보낸 (blocked 튜플, pose_ok)
        self.last_sent = 0.0

        self.pub = self.create_publisher(Interlock, '/forklift/interlock', LATCHED)
        self.gz = GzNode()
        opts = SubscribeOptions()
        opts.msgs_per_sec = 10
        if not self.gz.subscribe(Pose_V, f"/world/{self.p('world_name')}/dynamic_pose/info", self.on_poses, opts):
            self.get_logger().error('Gazebo 위치 토픽 구독 실패')
        self.create_timer(0.2, self.step)
        self.get_logger().info(f'인터록 시작: 지게차–팔레트 간격 {self.p("interlock_distance"):.1f} m 안이면 그 통로 막음 '
                               f'→ /forklift/interlock')

    def on_poses(self, msg):
        for pose in msg.pose:
            if pose.name == self.robot_name:
                q = pose.orientation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                with self.lock:
                    self.robot = (pose.position.x, pose.position.y, yaw)
                    self.robot_t = time.monotonic()
                return

    def step(self):
        now = time.monotonic()
        with self.lock:
            robot = self.robot if now - self.robot_t <= self.p('pose_timeout') else None
        held = [c for c, b in zip(COLORS, self.state[0]) if b] if self.state else []
        hit, gaps, why = decide(robot, self.zones, self.p('interlock_distance'), held, self.p('release_distance'))
        for c in hit:
            self.last_hit[c] = now
        blocked = tuple(now - self.last_hit[c] < self.p('release_time') for c in COLORS)
        if robot is not None and not hit and any(blocked):
            why = f'조건 없어짐 → {self.p("release_time"):.0f}초 뒤 풂'
        state = (blocked, robot is not None)
        if state != self.state:
            names = [KR[c] for c, b in zip(COLORS, blocked) if b]
            self.get_logger().info(f'인터록: {", ".join(names) if names else "없음"}' + (f' — {why}' if why else ''))
        if state != self.state or now - self.last_sent >= 0.5:
            m = Interlock()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = 'map'
            m.blocked = list(blocked)
            m.gap = [float(gaps[c]) for c in COLORS]
            m.pose_ok = robot is not None
            m.reason = why
            self.pub.publish(m)
            self.state, self.last_sent = state, now


def main():
    rclpy.init()
    node = InterlockNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
