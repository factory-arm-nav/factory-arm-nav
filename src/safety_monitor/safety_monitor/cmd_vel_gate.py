"""속도 명령 마지막 관문: Gazebo로 가는 /cmd_vel은 이 노드만 보낸다 (DECISION D-119).

왜 필요한가
  Gazebo DiffDrive는 명령이 끊겨도 마지막 속도를 계속 유지한다 (0.3 m/s로 4초에 1.15 m 더 감, 2026-12-02 측정).
  twist_mux는 잠금(비상정지)·시간 초과 때 0을 보내지 않고 조용해질 뿐이라, 그대로 두면 비상정지를 눌러도 계속 달린다.
  → 이 노드가 막아야 할 때 0을 20 Hz로 직접 보낸다.

  cmd_vel_mux (twist_mux 출력) ──▶ [이 노드] ──▶ cmd_vel ──▶ Gazebo
  /e_stop (Bool)      true면 0만 보냄 (관제 GUI 비상정지)
  /safety/stop (Bool) true면 0만 보냄 (safety_monitor: 사람이 가까움)
  /safety/heartbeat   safety_monitor가 판단할 때마다(5 Hz) 보냄. 1초 넘게 안 오면 0만 보냄 (D-121)
                      안전 모니터가 죽거나 멈추면 /safety/stop은 마지막 값(false)에 머물러 아무도 모름 → "센서가 없으면 멈춤"
                      require_heartbeat:=false면 검사 안 함 (sim_nav.launch.py safety:=false일 때)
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
from factory_interfaces.msg import SafetyAlert
from std_msgs.msg import Bool

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


class CmdVelGate(Node):
    def __init__(self):
        super().__init__('cmd_vel_gate')
        self.declare_parameter('input_timeout', 0.3)    # [s] 이보다 오래 입력이 없으면 세움
        self.declare_parameter('stop_hold', 1.0)        # [s] 세울 때 0을 보내는 시간
        self.declare_parameter('rate', 20.0)            # [Hz] 0을 보내는 주기
        self.declare_parameter('require_heartbeat', True)   # 안전 모니터 신호를 확인할지
        self.declare_parameter('heartbeat_timeout', 1.0)    # [s] 안전 모니터 신호가 이만큼 끊기면 세움
        p = lambda n: self.get_parameter(n).value       # noqa: E731
        self.timeout, self.hold = p('input_timeout'), p('stop_hold')
        self.require_hb, self.hb_timeout = p('require_heartbeat'), p('heartbeat_timeout')
        self.e_stop = False
        self.safety_stop = False
        self.monitor_lost = self.require_hb      # 첫 신호가 오기 전에는 세워 둠
        self.last_hb = 0.0
        self.hb_was_lost = False                 # 한 번 신호를 받은 뒤 끊긴 적이 있는지 (해제 경보용)
        self.last_in = 0.0
        self.zero_until = 0.0
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.state_pub = self.create_publisher(Bool, '/cmd_vel_gate/blocked', LATCHED)
        self.create_subscription(Twist, 'cmd_vel_mux', self.on_cmd, 10)
        self.create_subscription(Bool, '/e_stop', lambda m: self.set_flag('e_stop', m.data), LATCHED)
        self.create_subscription(Bool, '/safety/stop', lambda m: self.set_flag('safety_stop', m.data), LATCHED)
        self.alert_pub = self.create_publisher(SafetyAlert, '/safety/alert', 10)
        if self.require_hb:
            self.create_subscription(Bool, '/safety/heartbeat', self.on_heartbeat, 10)
        self.create_timer(1.0 / p('rate'), self.tick)
        self._publish_state()
        self.get_logger().info('속도 명령 관문 시작: cmd_vel_mux → cmd_vel (비상정지·안전 정지면 0)'
                               + (f', 안전 모니터 신호 {self.hb_timeout:.1f}초 끊기면 0' if self.require_hb else
                                  ', 안전 모니터 신호 검사 안 함'))

    def blocked(self):
        return self.e_stop or self.safety_stop or self.monitor_lost

    def on_heartbeat(self, _msg):
        self.last_hb = time.monotonic()
        if self.monitor_lost:
            self.set_flag('monitor_lost', False)

    def set_flag(self, name, value):
        if getattr(self, name) == bool(value):
            return
        setattr(self, name, bool(value))
        what = {'e_stop': '비상정지', 'safety_stop': '안전 정지', 'monitor_lost': '안전 모니터 신호 끊김'}[name]
        self.get_logger().warn(f'{what} {"켜짐 → 0만 보냄" if value else "해제"}')
        # 시작할 때 첫 신호로 풀리는 것은 경보로 남기지 않음 (끊긴 적이 없으므로)
        if name == 'monitor_lost' and (value or self.hb_was_lost):
            self.hb_was_lost = bool(value)
            a = SafetyAlert()
            a.header.stamp = self.get_clock().now().to_msg()
            a.level = SafetyAlert.LEVEL_DANGER if value else SafetyAlert.LEVEL_INFO
            a.type, a.distance = 'MONITOR_LOST', -1.0
            a.message = (f'안전 모니터 신호 {self.hb_timeout:.0f}초 넘게 끊김 — 지게차 정지' if value
                         else '안전 모니터 신호 다시 옴 — 정지 해제')
            self.alert_pub.publish(a)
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
        # 첫 신호 전(last_hb == 0)은 처음부터 monitor_lost=True라 따로 볼 필요 없음
        if self.require_hb and self.last_hb and not self.monitor_lost and now - self.last_hb > self.hb_timeout:
            self.set_flag('monitor_lost', True)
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
