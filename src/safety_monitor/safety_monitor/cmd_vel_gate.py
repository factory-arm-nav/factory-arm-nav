"""속도 명령 마지막 관문: Gazebo로 가는 /cmd_vel은 이 노드만 보낸다 (DECISION D-119).

왜 필요한가
  Gazebo DiffDrive는 명령이 끊겨도 마지막 속도를 계속 유지한다 (0.3 m/s로 4초에 1.15 m 더 감, 2026-12-02 측정).
  twist_mux는 잠금(비상정지)·시간 초과 때 0을 보내지 않고 조용해질 뿐이라, 그대로 두면 비상정지를 눌러도 계속 달린다.
  → 이 노드가 막아야 할 때 0을 20 Hz로 직접 보낸다.

  cmd_vel_mux (twist_mux 출력) ──▶ [이 노드] ──▶ cmd_vel ──▶ Gazebo
  /e_stop (Bool)      true면 0만 보냄 (관제 GUI 비상정지)
  /safety/stop (Bool) true면 0만 보냄 (safety_monitor: 사람이 가까움)
  입력이 0.3초 넘게 끊기면 1초 동안 0을 보내 확실히 세운 뒤 조용해짐
  (계속 0을 보내지 않는 이유: 시험 스크립트가 cmd_vel을 직접 보낼 때 방해하지 않게)

성능: 시뮬레이션 시간을 쓰지 않는다(time.monotonic).
"""
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


class CmdVelGate(Node):
    def __init__(self):
        super().__init__('cmd_vel_gate')
        self.declare_parameter('input_timeout', 0.3)    # [s] 이보다 오래 입력이 없으면 세움
        self.declare_parameter('stop_hold', 1.0)        # [s] 세울 때 0을 보내는 시간
        self.declare_parameter('rate', 20.0)            # [Hz] 0을 보내는 주기
        p = lambda n: self.get_parameter(n).value       # noqa: E731
        self.timeout, self.hold = p('input_timeout'), p('stop_hold')
        self.e_stop = False
        self.safety_stop = False
        self.last_in = 0.0
        self.zero_until = 0.0
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.state_pub = self.create_publisher(Bool, '/cmd_vel_gate/blocked', LATCHED)
        self.create_subscription(Twist, 'cmd_vel_mux', self.on_cmd, 10)
        self.create_subscription(Bool, '/e_stop', lambda m: self.set_flag('e_stop', m.data), LATCHED)
        self.create_subscription(Bool, '/safety/stop', lambda m: self.set_flag('safety_stop', m.data), LATCHED)
        self.create_timer(1.0 / p('rate'), self.tick)
        self._publish_state()
        self.get_logger().info('속도 명령 관문 시작: cmd_vel_mux → cmd_vel (비상정지·안전 정지면 0)')

    def blocked(self):
        return self.e_stop or self.safety_stop

    def set_flag(self, name, value):
        if getattr(self, name) == bool(value):
            return
        setattr(self, name, bool(value))
        what = '비상정지' if name == 'e_stop' else '안전 정지'
        self.get_logger().warn(f'{what} {"켜짐 → 0만 보냄" if value else "해제"}')
        if self.blocked():
            self.pub.publish(Twist())            # 다음 주기를 기다리지 않고 바로 세움
        self._publish_state()

    def _publish_state(self):
        self.state_pub.publish(Bool(data=self.blocked()))

    def on_cmd(self, msg):
        now = time.monotonic()
        self.last_in = now
        if self.blocked():
            return                                # tick이 0을 보냄
        self.pub.publish(msg)
        self.zero_until = 0.0

    def tick(self):
        now = time.monotonic()
        if self.blocked():
            self.pub.publish(Twist())
            return
        if self.last_in and now - self.last_in > self.timeout:
            if self.zero_until == 0.0:
                self.zero_until = now + self.hold     # 끊긴 직후 1초 동안 0
            if now < self.zero_until:
                self.pub.publish(Twist())


def main():
    rclpy.init()
    node = CmdVelGate()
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
