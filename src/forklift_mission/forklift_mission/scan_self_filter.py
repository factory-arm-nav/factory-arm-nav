"""라이다 자기 제거 필터: 지게차 외곽(포크·실은 팔레트 포함) 안에 찍힌 라이다 점을 지운다.

왜 필요한가
  팔레트를 포크에 실으면 팔레트 받침이 라이다(차체 앞 아래 0.15 m)에 0.25 ~ 0.6 m로 보인다.
  Nav2 collision_monitor는 "외곽 안 장애물 = 이미 부딪힘"으로 보고 속도를 0으로 만든다 → 싣고 나면 못 움직임.
  외곽 안의 점은 자기 몸이거나 실은 짐이므로 지워도 된다 (외곽 안에 진짜 장애물이 있으면 이미 닿은 것).
  코스트맵은 원래 외곽 안 칸을 지우므로(footprint clearing) collision_monitor만 이 토픽을 쓴다.

  /scan  (sensor_msgs/LaserScan, 프레임 base_scan)  →  /scan_filtered (외곽 안 점은 inf)

외곽 (base_link 기준, forklift.urdf.xacro·Nav2 footprint와 같음): x −0.50 ~ +1.10, y ±0.30, 여유 2 cm
라이다 위치 (base_link 기준): x +0.37, y 0  → 라이다 좌표의 점에 0.37을 더해 base_link 좌표로 봄

성능: 시뮬레이션 시간을 쓰지 않는다(헤더 시각은 받은 그대로 복사). 10 Hz × 270점이라 가볍다.
"""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class ScanSelfFilter(Node):
    def __init__(self):
        super().__init__('scan_self_filter')
        self.declare_parameter('box_x_min', -0.50)
        self.declare_parameter('box_x_max', 1.10)
        self.declare_parameter('box_half_width', 0.30)
        self.declare_parameter('margin', 0.02)
        self.declare_parameter('lidar_x', 0.37)        # base_link에서 라이다까지 (scan_joint)
        p = lambda n: self.get_parameter(n).value       # noqa: E731
        m = p('margin')
        self.x0, self.x1 = p('box_x_min') - m, p('box_x_max') + m
        self.hw = p('box_half_width') + m
        self.lx = p('lidar_x')
        self._cos_sin = None
        self.pub = self.create_publisher(LaserScan, 'scan_filtered', qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)

    def on_scan(self, msg: LaserScan):
        n = len(msg.ranges)
        if self._cos_sin is None or len(self._cos_sin) != n:      # 빔 각도는 바뀌지 않으므로 한 번만 계산
            self._cos_sin = [(math.cos(msg.angle_min + i * msg.angle_increment),
                              math.sin(msg.angle_min + i * msg.angle_increment)) for i in range(n)]
        out = list(msg.ranges)
        for i, r in enumerate(out):
            if not math.isfinite(r):
                continue
            c, s = self._cos_sin[i]
            bx, by = self.lx + r * c, r * s
            if self.x0 <= bx <= self.x1 and -self.hw <= by <= self.hw:
                out[i] = math.inf
        msg.ranges = out
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ScanSelfFilter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
