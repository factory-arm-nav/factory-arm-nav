"""ROS 2 ↔ Qt 연결: ROS 메시지를 백그라운드 스레드에서 받아 Qt 시그널로 화면에 넘긴다.

관제 GUI(지게차 담당)와 업무 화면(성민)이 함께 쓴다. 바꿀 때는 상대에게 리뷰받을 것.

쓰는 법
    app = QApplication(sys.argv)
    bridge = RosQtBridge('control_gui')
    bridge.robot_pose.connect(lambda x, y, yaw: ...)   # 화면 쪽 함수 연결
    bridge.start()                                     # ROS 스레드 시작
    app.aboutToQuit.connect(bridge.shutdown)

왜 이렇게 하나
- Qt 화면은 메인 스레드에서만 그릴 수 있고, rclpy는 spin()이 계속 돌아야 메시지를 받는다.
- 그래서 rclpy는 별도 스레드에서 돌리고, 받은 데이터는 Qt 시그널로 보낸다.
  시그널은 다른 스레드에서 보내도 Qt가 메인 스레드 큐에 넣어 안전하게 전달한다.

시뮬레이션 시간을 /clock으로 받지 않는 이유 (2026-12-03 측정)
- use_sim_time을 켜면 rclpy가 /clock을 전부 받는다. Gazebo는 /clock을 약 690 Hz로 보내서
  아무 일도 안 하는 Python 노드도 CPU 한 코어의 95 %를 쓴다 → 시뮬레이션 RTF 0.92 → 0.68.
- 대신 Gazebo가 보내는 odom → base_footprint TF(10 Hz)의 시각 도장을 시뮬레이션 시간으로 쓴다.
  노드 시계·타이머는 벽시계. ROS 메시지에 넣을 시각은 sim_stamp()를 쓴다.
"""
import math
import threading
from dataclasses import dataclass

import numpy as np
import rclpy
from factory_interfaces.msg import Inventory, SafetyAlert
from geometry_msgs.msg import PoseArray
from nav_msgs.msg import OccupancyGrid, Path
from sensor_msgs.msg import Image
from PySide6.QtCore import QObject, Signal
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from builtin_interfaces.msg import Time as TimeMsg
from std_msgs.msg import Bool, Empty, String
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener


@dataclass
class MapData:
    """지도 한 장. image[행, 열]: 0 빈 곳, 100 장애물, -1 모름. 행 0 = 지도 아래쪽(y 최소)."""
    image: np.ndarray
    resolution: float      # m/칸
    origin_x: float        # 칸 (0, 0)의 world 좌표
    origin_y: float


class RosQtBridge(QObject):
    # ---- 화면 쪽에서 connect 해서 쓰는 시그널 ----
    map_received = Signal(object)            # MapData
    robot_pose = Signal(float, float, float)  # x, y, yaw [m, m, rad] (map 기준)
    path_received = Signal(object)           # [(x, y), ...] Nav2 전역 경로
    inventory_received = Signal(object)      # factory_interfaces/Inventory
    safety_alert = Signal(object)            # factory_interfaces/SafetyAlert
    sim_time = Signal(float)                 # 시뮬레이션 시간 [s], 10 Hz
    pose_lost = Signal(str)                  # 로봇 위치를 못 구할 때 이유
    time_reset = Signal()                    # 시뮬레이션 시간이 뒤로 감 (다시 시작) → 화면의 자취·경로 지우기
    e_stop_state = Signal(bool)              # /e_stop 현재 값 (어느 화면에서 눌러도 같이 보임)
    pose_image = Signal(object)              # /safety/pose_image: np.ndarray (행, 열, 3) BGR — 자세추정 그림
    people_received = Signal(object)         # [(x, y, yaw), ...] 걷는 사람 실제 위치 (시뮬레이션에만 있음)
    people_event = Signal(str)               # 사람이 멈춤·비켜섬·뛰어듦 글

    def __init__(self, node_name: str, robot_frame: str = 'base_link', map_frame: str = 'map',
                 pose_rate_hz: float = 10.0, odom_frame: str = 'odom'):
        super().__init__()
        self._node_name = node_name
        self._robot_frame = robot_frame
        self._map_frame = map_frame
        self._pose_period = 1.0 / pose_rate_hz
        self._odom_frame = odom_frame
        self._sim_stamp = None           # 마지막으로 받은 시뮬레이션 시각 (builtin_interfaces/Time)
        self._thread = None
        self._executor = None
        self.node = None

    # ---- 시작·종료 ----
    def start(self):
        if not rclpy.ok():
            rclpy.init()
        self.node = rclpy.create_node(self._node_name)     # use_sim_time 끔 (위 설명: /clock 690 Hz)
        self._setup_ros()
        self._executor = MultiThreadedExecutor(num_threads=2)
        self._executor.add_node(self.node)
        self._thread = threading.Thread(target=self._spin, name='ros_spin', daemon=True)
        self._thread.start()

    def shutdown(self):
        if self._executor is not None:
            self._executor.shutdown()
        if self.node is not None:
            self.node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    def _spin(self):
        try:
            self._executor.spin()
        except (ExternalShutdownException, rclpy.executors.ShutdownException):
            pass

    # ---- 구독 설정 ----
    def _setup_ros(self):
        n = self.node
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        n.create_subscription(OccupancyGrid, '/map', self._on_map, latched)
        n.create_subscription(Path, '/plan', self._on_path, 10)
        # emit을 바로 넘기면 rclpy가 콜백 서명을 못 읽어 오류 → 일반 함수로 감쌈
        n.create_subscription(Inventory, '/inventory', lambda m: self.inventory_received.emit(m), 10)
        n.create_subscription(SafetyAlert, '/safety/alert', lambda m: self.safety_alert.emit(m), 10)
        # 비상정지: 잠금 값이라 늦게 켠 화면도 현재 상태를 받도록 TRANSIENT_LOCAL (twist_mux·cmd_vel_gate와 같음)
        self._e_stop_pub = n.create_publisher(Bool, '/e_stop', latched)
        n.create_subscription(Bool, '/e_stop', lambda m: self.e_stop_state.emit(bool(m.data)), latched)
        n.create_subscription(Image, '/safety/pose_image', self._on_pose_image, qos_profile_sensor_data)

        # 시뮬레이션의 걷는 사람 (factory_gazebo/plugins/people_controller.py)
        n.create_subscription(PoseArray, '/people/poses', self._on_people, 10)
        n.create_subscription(String, '/people/event', lambda m: self.people_event.emit(m.data), 10)
        self._surprise_pub = n.create_publisher(Empty, '/people/surprise', 10)

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, n)
        n.create_timer(self._pose_period, self._poll_pose)
        # 시뮬레이션 시간: odom → 로봇 TF의 시각 도장 (Gazebo가 보냄, 앞당긴 시각을 쓰는 AMCL map → odom은 안 씀)
        n.create_subscription(TFMessage, '/tf', self._on_tf_stamp, QoSProfile(depth=100))

    def _on_tf_stamp(self, msg: TFMessage):
        for t in msg.transforms:
            if t.header.frame_id != self._odom_frame:
                continue
            st = t.header.stamp
            last = self._sim_stamp
            self._sim_stamp = st
            # 시뮬레이션을 다시 시작하면 시간이 0으로 돌아간다. 그대로 두면 TF 버퍼가 새 데이터를
            # '과거 데이터(TF_OLD_DATA)'로 보고 버려서 로봇 위치가 멈춘다 → 1초 넘게 뒤로 가면 버퍼를 비운다.
            if last is not None and (st.sec + st.nanosec * 1e-9) < (last.sec + last.nanosec * 1e-9) - 1.0:
                self._tf_buffer.clear()
                self.time_reset.emit()
            return

    def sim_stamp(self) -> TimeMsg:
        """ROS 메시지 header.stamp에 넣을 시뮬레이션 시각. 아직 모르면 0 (= '가장 최근'으로 해석됨)."""
        return self._sim_stamp if self._sim_stamp is not None else TimeMsg()

    def set_e_stop(self, on: bool):
        """비상정지 걸기(True)·풀기(False). 지게차는 cmd_vel_gate가 바로 세운다 (DECISION D-119)."""
        if self.node is not None:
            self._e_stop_pub.publish(Bool(data=bool(on)))

    def surprise_person(self):
        """돌발 보행자: 60초 안에 가까운 사람이 달리는 지게차 앞으로 뛰어든다 (긴급제동 시험)."""
        if self.node is not None:
            self._surprise_pub.publish(Empty())

    def _on_people(self, msg: PoseArray):
        self.people_received.emit([(p.position.x, p.position.y, 2 * math.atan2(p.orientation.z, p.orientation.w))
                                   for p in msg.poses])

    def _on_pose_image(self, msg: Image):
        if msg.encoding not in ('bgr8', 'rgb8'):
            return
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step // 3, 3)[:, :msg.width]
        if msg.encoding == 'rgb8':
            img = img[:, :, ::-1]
        self.pose_image.emit(np.ascontiguousarray(img))

    def _on_map(self, msg: OccupancyGrid):
        info = msg.info
        img = np.array(msg.data, dtype=np.int8).reshape(info.height, info.width)
        self.map_received.emit(MapData(img, info.resolution, info.origin.position.x, info.origin.position.y))

    def _on_path(self, msg: Path):
        self.path_received.emit([(p.pose.position.x, p.pose.position.y) for p in msg.poses])

    def _poll_pose(self):
        if self._sim_stamp is not None:     # 10 Hz
            self.sim_time.emit(self._sim_stamp.sec + self._sim_stamp.nanosec * 1e-9)
        try:
            t = self._tf_buffer.lookup_transform(self._map_frame, self._robot_frame, rclpy.time.Time())
        except Exception as e:  # 아직 위치 추정 전이거나 TF 끊김
            self.pose_lost.emit(type(e).__name__)
            return
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.robot_pose.emit(t.transform.translation.x, t.transform.translation.y, yaw)
