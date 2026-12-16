"""안전 모니터: 전방 카메라 자세추정(YOLO pose)으로 사람을 찾고, 라이다로 거리를 재서 감속·정지한다 (DECISION D-108, D-119).

  /forklift/camera/image_raw ─┐
  /scan_filtered (라이다)     ─┼─▶ [이 노드] ─┬─▶ /safety/stop (Bool)        → cmd_vel_gate가 0을 보냄 (정지)
  /e_stop (비상정지 상태)     ─┘              ├─▶ /speed_limit (SpeedLimit)  → Nav2 controller 감속
                                              ├─▶ /safety/alert (SafetyAlert) → 관제 GUI·업무 화면 경보
                                              ├─▶ /safety/pose_image (Image) → 관제 GUI 전방 카메라 (뼈대 그림)
                                              ├─▶ /safety/horn (Empty)       → 경적: 지게차를 못 보는 사람에게 (D-126)
                                              └─▶ /safety/heartbeat (Bool)   → cmd_vel_gate: 판단할 때마다(5 Hz) 보냄.
                                                  1초 넘게 끊기면 관문이 지게차를 세움 (이 노드가 죽거나 멈춘 경우, D-121)

판단 (거리는 라이다 기준, 라이다 = 지게차 중심에서 앞 0.37 m)
  정지  DANGER : 경로 위(지게차 폭 ±0.3 m + 여유 0.5 m 안, 앞쪽) 사람이 2.0 m 안, 또는 어디든 1.2 m 안
                 2.0 m = 감지 지연 0.3초 × 1.0 m/s(0.3 m) + 제동 0.5 m(1.0 m/s², 감속 1.0) + 포크 끝까지 0.73 m + 여유 0.5 m
  감속  CAUTION: 4.0 m 안 → Nav2 최고 속도 30 % (0.3 m/s, 제동 거리 약 0.05 m)
  쓰러짐 PERSON_FALLEN: 어깨–엉덩이 선이 세로에서 60° 넘게 기움(또는 상자가 가로로 김, 또는 그 거리에 선 키의 절반보다 낮음) → 경보, 4.0 m 안이면 정지
                 3번 연속(0.6초) 같은 자리에서 그렇게 보일 때만. 화면 옆 끝에 잘린 상자는 모양으로 판단하지 않음
                 (2026-12-11: 한 장짜리 오탐으로 멈춘 일 2번 → 추가)
                 5 m보다 먼 사람은 화소가 모자라 판단하지 않음. 로봇팔 쪽(1.0 m 안을 지나는 방향)도 뺌
                 (2026-12-16: 화면 끝에 발만 보인 사람, 7.6 m 앞 사람, 로봇팔을 잘못 봄)
  대기 중 (2026-12-16): 반출·주행 중이 아니고 바퀴도 멈춰 있으면 사람이 가까워도 경보를 내지 않음 (지나가는 사람마다 울려서).
                 정지 신호(/safety/stop)는 그대로 보냄 → 사람 앞에서 출발하지 않음. 쓰러진 사람은 2초 이어서 보일 때만 알림.
                 지금 임무 중인지는 /safety/on_duty (Bool)
  지게차를 못 보는 사람 PERSON_UNAWARE (D-126, 2026-12-11): 관절 17개로 몸 방향을 추정(person_head.py)해 지게차 쪽에서 100° 넘게
                 돌아서 있으면(2번 연속) 스스로 피하지 못한다고 보고 더 일찍 조심함
                 → 앞쪽 6.0 m부터 감속(보통 4.0), 경로 위 2.6 m에서 정지(보통 2.0), 달리는 중이면 경적(3초에 한 번까지)
                 고개만 숙인 '한눈팔기'는 몸 방향으로 알 수 없음 → 원래 거리 규칙이 맡음
  쓰러짐 판단도 학습한 신경망이 있으면 그것을 씀 (없으면 위의 기울기·모양 규칙)
  지나가는 사람 기억 (2026-12-11): 2.5 m 안에서 본 사람이 카메라 화각 밖(옆·뒤)으로 나가도 6초 동안 그 자리에 있다고 보고
                 감속을 유지 → 처음엔 화각을 벗어나는 순간 감속이 풀려 사람 옆 0.7 m를 1 m/s로 지나감
  횡단보도 양보 (D-119, 2026-12-02): 카메라로 본 횡단보도 위 사람을 지도 좌표(AMCL TF)로 추적(위치·걷는 속도, 화면 밖으로
                 나가도 6초 예측). 포크 끝이 횡단보도 2.0 m 앞일 때, 건너는 동안(폭 1.2 + 차 길이 1.6 + 여유 0.6 m ÷ 1.0 m/s
                 ≈ 3.4초 + 1초) 사람이 지나갈 자리 ±1.1 m에 들어올 것으로 보이면 횡단보도 앞에서 정지·대기.
                 이미 들어선 뒤에는 이 규칙으로 멈추지 않음(빨리 빠져나감). 걷는 방향을 모르면 지게차 쪽으로 1 m/s로 가정
                 → 첫 시험에서 옆으로 걸어 들어온 사람과 접촉(−25 cm) 2번이 모두 횡단보도였음
  해제: 조건이 1.0초 동안 없으면 (깜빡임 방지)
  카메라 끊김 CAMERA_LOST (D-121): 영상이 끊기면 사람을 볼 수 없으므로 정지 ("센서가 없으면 멈춤")
                 기준은 시뮬레이션 시간: 라이다 시각 − 마지막 영상 시각 > 1.0초. 벽시계로 재면 PC가 바빠 시뮬레이션이
                 느려질 때(실시간 비율 0.34에서 영상 1.6 Hz) 헛정지함 (2026-12-07 시험). 라이다까지 멈추면 벽시계 5초로 판단

거리 재기 (2026-12-02 수정: 처음엔 그 방향 라이다 최솟값 → 오탐 정지 11/12건)
  1) 카메라: 발끝 화소 + 카메라 높이 1.40 m·기울기 0.30 rad → 바닥까지 거리 (약 1.5 m보다 가까우면 발이 화면 밖)
  2) 라이다: 사람 상자 가로 범위(가운데 60 %)를 각도로 바꿔 그 방향 빔들 (/scan_filtered: 자기 몸·실은 팔레트 지움)
  3) 라이다 빔 중 카메라 추정과 가장 가까운 값을 쓴다. 차이가 max(0.7 m, 35 %)보다 크면 사람 앞의 팔레트·컨베이어를
     본 것이므로 카메라 추정을 쓴다. 발이 화면 밖(가까움)이면 라이다 최솟값 (안전 쪽)

성능: 모델 추론은 5 Hz (약 40 ms/장 → CPU 약 0.2코어), 시뮬레이션 시간을 쓰지 않는다.
실행: ultralytics가 가상환경에 있으므로 `ros2 run --prefix <.venv>/bin/python3 safety_monitor safety_monitor`
      (sim_nav.launch.py가 가상환경 python을 찾아 붙여 줌)
"""
import math
import os
import threading
import time

import numpy as np
import rclpy
import yaml
from action_msgs.msg import GoalStatus, GoalStatusArray
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from factory_interfaces.msg import SafetyAlert
from nav2_msgs.msg import SpeedLimit
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_action_status_default,
                       qos_profile_sensor_data)
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseArray
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Bool, Empty
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

from safety_monitor.person_head import PersonHead

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
KP_L_SHOULDER, KP_R_SHOULDER, KP_L_HIP, KP_R_HIP = 5, 6, 11, 12      # COCO 관절 번호


def find_model(name):
    """models/<name>을 작업 폴더에서 찾는다 (symlink-install이면 이 파일의 실제 위치 = src/safety_monitor/...)."""
    here = os.path.realpath(__file__)
    for up in range(2, 7):
        ws = here
        for _ in range(up):
            ws = os.path.dirname(ws)
        cand = os.path.join(ws, 'models', name)
        if os.path.exists(cand):
            return cand
    return None


class SafetyMonitor(Node):
    def __init__(self):
        super().__init__('safety_monitor')
        dp = self.declare_parameter
        dp('model', 'person_pose_forklift.pt')     # 지게차 카메라 사진으로 이어서 학습한 모델 (scripts/person_pose/train.py)
        dp('model_fallback', 'yolo11n-pose.pt')    # 위 파일이 없으면 공개 모델 (ultralytics가 내려받음)
        dp('head', 'person_head.npz')      # 관절 → 몸 방향·쓰러짐 신경망. 없거나 ''이면 예전 규칙만 씀
        dp('back_angle', 100.0)            # [°] 이보다 돌아서 있으면 지게차를 못 보는 사람
        dp('unaware_frames', 2)            # 연속으로 이만큼 그렇게 보여야 인정 (5 Hz → 0.4초)
        dp('unaware_stop', 2.6)            # [m] 못 보는 사람이 경로 위일 때 정지 거리
        dp('unaware_slow', 6.0)            # [m] 못 보는 사람이 앞쪽 좌우 2.5 m 안일 때 감속 거리
        dp('horn_period', 3.0)             # [s] 경적 최소 간격 (0이면 경적 안 울림)
        dp('conf', 0.5)                    # 학습한 모델의 신뢰도 기준. 0.35면 기둥과 팔레트 사이 틈을 사람(0.37)으로 봄.
                                           # 0.5로 올려도 4 m 안 누운 사람을 찾는 비율은 그대로 (2026-12-11)
        dp('conf_fallback', 0.35)          # 공개 모델을 쓸 때. 0.5 → 0.35: 가까운 사람을 놓친 경우가 있어서 (2026-12-02)
        dp('rate', 5.0)                    # [Hz] 추론 주기
        dp('camera_hfov', 2.0)             # [rad] forklift.urdf.xacro front_camera (1.2 → 2.0, 2026-12-02)
        dp('camera_x', 0.46)               # [m] base_link에서 카메라 (마스트 0.40 + 0.06)
        dp('camera_height', 1.40)          # [m] 바닥에서 카메라 (base_link 0.08 + 마스트 1.32)
        dp('camera_pitch', 0.30)           # [rad] 아래로
        dp('lidar_x', 0.37)                # [m] base_link에서 라이다
        dp('half_width', 0.30)             # [m] 지게차 반폭
        dp('path_margin', 0.50)            # [m] 경로 양옆 여유
        dp('stop_distance', 2.0)           # [m] 경로 위 사람 → 정지
        dp('near_stop_distance', 1.2)      # [m] 어디든 → 정지
        dp('slow_distance', 4.0)           # [m] → 감속
        dp('slow_percent', 30.0)           # [%] 감속할 때 Nav2 최고 속도 비율
        dp('clear_time', 1.0)              # [s] 조건이 이만큼 없으면 해제
        dp('camera_timeout', 1.0)          # [s, 시뮬레이션 시간] 라이다는 오는데 영상이 이만큼 늦으면 정지 (카메라 10 Hz)
        dp('camera_timeout_wall', 5.0)     # [s, 벽시계] 영상이 아예 이만큼 안 오면 정지 (라이다도 멈춘 경우 대비)
        dp('fallen_angle', 60.0)           # [°] 몸통이 세로에서 이만큼 넘게 기울면 쓰러짐
        dp('fallen_frames', 3)             # 연속으로 이만큼 쓰러져 보여야 쓰러짐 (5 Hz → 0.6초)
        dp('fallen_range', 5.0)            # [m] 이보다 먼 사람은 쓰러짐을 판단하지 않음
        dp('arm_radius', 1.0)              # [m] 로봇팔 둘레 이 안을 지나 보이는 것은 쓰러짐을 판단하지 않음 (셀 안 사람은 CELL_INTRUSION이 맡음)
        dp('fallen_frames_idle', 10)       # 대기 중에는 이만큼 이어져야 쓰러짐 (2초). 서둘러 멈출 일이 없으므로 더 확실할 때만
        dp('duty_hold', 3.0)               # [s] 움직임이 끝난 뒤 이만큼은 임무 중으로 봄
        dp('side_distance', 2.5)           # [m] 화각 밖으로 나간 사람이 이 안이면 감속 유지
        dp('side_time', 6.0)               # [s] 화각 밖 사람을 기억하는 시간
        dp('scan_topic', '/scan_filtered')  # 자기 몸·실은 팔레트를 지운 라이다 (원본 /scan이면 실은 팔레트가 0.3 m로 보임)
        dp('match_tolerance', 0.7)         # [m] 라이다–카메라 거리 차이 허용 (거리의 35 %와 큰 쪽)
        dp('crosswalk_approach', 2.0)      # [m] 포크 끝이 횡단보도 이만큼 앞이면 진입 판단
        dp('crosswalk_track_time', 6.0)    # [s] 마지막으로 본 뒤 이만큼 예측을 유지
        dp('person_speed', 1.0)            # [m/s] 방향을 모르는 사람의 가정 속도
        dp('crossing_speed', 1.0)          # [m/s] 지게차가 건널 때 속도 (Nav2 최고 속도)
        dp('debug', False)                 # True면 정지할 때 검출 내용(상자·각도·거리)을 로그로 남김
        dp('trace_file', '')               # 비어 있지 않으면 매 판단을 한 줄씩 기록 (시각, 검출, 거리, 횡단보도 상태)
        dp('debug_dir', '')                # 비어 있지 않으면 정지할 때 그림도 저장 (원인 분석용)
        p = lambda n: self.get_parameter(n).value      # noqa: E731
        self.p = p

        from ultralytics import YOLO                    # 가상환경에만 있음 → 늦게 불러 오류 메시지를 알아보기 쉽게
        import torch
        self.device = 'cuda:0' if torch.cuda.is_available() else 'cpu'
        if self.device == 'cpu':
            torch.set_num_threads(2)                    # CPU PC에서는 Gazebo·Nav2와 CPU를 나눠 씀
        ours = find_model(p('model'))
        path = ours or find_model(p('model_fallback')) or p('model_fallback')
        head = find_model(p('head')) if ours and p('head') else None     # 신경망은 학습한 모델의 관절에 맞춰져 있음
        self.head = PersonHead(head) if head else None
        self.model = YOLO(path)
        self.conf = p('conf') if ours else p('conf_fallback')
        self.model.predict(np.zeros((480, 640, 3), np.uint8), device=self.device, verbose=False)   # 첫 추론 준비를 미리
        dev_name = f'{self.device} ({torch.cuda.get_device_name(0)})' if self.device.startswith('cuda') else 'cpu'
        self.get_logger().info(f'자세추정 모델: {path}, 장치: {dev_name}, 방향·쓰러짐 판단: {head or "규칙 (학습한 파일 없음)"}')

        zp = os.path.join(get_package_share_directory('factory_gazebo'), 'config', 'zone_poses.yaml')
        with open(zp) as f:
            self.cw = yaml.safe_load(f)['walkways']['crosswalk']      # {x_min, x_max, y_min, y_max}
        self.cw_tracks = []                 # 횡단보도 위 사람: dict(y, vy, n, t)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.yield_active = False
        self.fallen_prev = []               # 직전 판단의 쓰러짐 후보 [(상자 가운데 x, y, 연속 횟수)]
        self.back_prev = []                 # 직전 판단의 등진 사람 후보 (fallen_prev와 같은 꼴)
        self.horn_t = 0.0                   # 마지막 경적 시각
        self.side_people = []               # 마지막으로 본 사람 위치 (지도 좌표) [(x, y, 시각)]
        self.last_people = []               # GPU 실시간 영상 덧그리기용 최근 검출 결과
        self.cell_intrusion = False         # 분류 셀(UR10e 반경 1.55 m) 작업자 침입 여부
        self.active_goals = {}              # 진행 중인 액션 (반출, Nav2 주행) {이름: 참/거짓}
        self.duty_t = 0.0                   # 마지막으로 임무 중이던 시각
        self.on_duty = None
        self.v = 0.0                        # 지게차 앞뒤 속도 [m/s] (/odom)

        self.bridge = CvBridge()
        self.lock = threading.Lock()
        self.image = None
        self.last_image_t = 0.0             # 마지막 영상을 받은 시각 (time.monotonic)
        self.last_image_stamp = None        # 마지막 영상의 시뮬레이션 시각 [s]
        self.last_scan_stamp = None         # 마지막 라이다의 시뮬레이션 시각 [s]
        self.cam_lost_active = False
        self.scan = None
        self.e_stop = False
        self.stop_active = False
        self.slow_active = False
        self.last_stop_cond = 0.0
        self.last_slow_cond = 0.0
        self.last_alert = (None, None, 0.0)

        self.stop_pub = self.create_publisher(Bool, '/safety/stop', LATCHED)
        self.limit_pub = self.create_publisher(SpeedLimit, '/speed_limit', 10)
        self.alert_pub = self.create_publisher(SafetyAlert, '/safety/alert', 10)
        self.img_pub = self.create_publisher(Image, '/safety/pose_image', 2)
        self.horn_pub = self.create_publisher(Empty, '/safety/horn', 10)
        self.duty_pub = self.create_publisher(Bool, '/safety/on_duty', LATCHED)
        self.hb_pub = self.create_publisher(Bool, '/safety/heartbeat', 10)
        self.create_subscription(Image, '/forklift/camera/image_raw', self.on_image, qos_profile_sensor_data)
        self.create_subscription(LaserScan, p('scan_topic'), self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Bool, '/e_stop', self.on_estop, LATCHED)
        self.create_subscription(Odometry, '/odom', lambda m: setattr(self, 'v', m.twist.twist.linear.x), 10)
        self.create_subscription(PoseArray, '/people/poses', self.on_people_poses, 10)
        for a in ('/forklift/fetch_zone', '/navigate_to_pose', '/navigate_through_poses'):
            self.create_subscription(GoalStatusArray, a + '/_action/status', lambda m, a=a: self.on_goals(a, m),
                                     qos_profile_action_status_default)
        self.sort_stop_cli = self.create_client(Trigger, '/sort_manager/stop')
        self.stop_pub.publish(Bool(data=False))
        self.create_timer(1.0 / p('rate'), self.step)
        self.get_logger().info(f'안전 모니터 시작: 경로 위 {p("stop_distance")} m·어디든 {p("near_stop_distance")} m 정지, '
                               f'{p("slow_distance")} m 감속 {p("slow_percent"):.0f} %')

    # ------------------------------------------------------------------ 받기
    def on_image(self, msg):
        with self.lock:
            self.image = msg
            self.last_image_t = time.monotonic()
            self.last_image_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            people = list(self.last_people)
        if self.device.startswith('cuda') and self.img_pub.get_subscription_count() > 0:
            self.publish_live_image(msg, people)

    def on_scan(self, msg):
        self.scan = msg
        self.last_scan_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def on_goals(self, name, msg):
        self.active_goals[name] = any(s.status in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING,
                                                   GoalStatus.STATUS_CANCELING) for s in msg.status_list)

    def check_duty(self):
        """지게차가 일하는 중인지 (반출·주행 명령이 있거나 움직이는 중). 사람 때문에 멈춰 기다리는 것도 일하는 중."""
        now = time.monotonic()
        if any(self.active_goals.values()) or abs(self.v) > 0.05:
            self.duty_t = now
        duty = now - self.duty_t < self.p('duty_hold')
        if duty != self.on_duty:
            self.on_duty = duty
            self.last_alert = (None, None, 0.0)
            self.duty_pub.publish(Bool(data=duty))
            self.get_logger().info('임무 시작 → 사람 접근 경보 켬' if duty else '대기 중 → 사람 접근 경보 쉼 (정지 신호는 유지)')

    def on_people_poses(self, msg):
        """분류 셀(UR10e 원점 반경 1.55 m) 작업자 침입 감시 → 침입 시 경보 + 분류 일시정지."""
        dists = [math.hypot(p.position.x, p.position.y) for p in msg.poses]
        near = min(dists) if dists else 99.0
        intruded = near <= 1.55
        if intruded and not self.cell_intrusion:
            self.cell_intrusion = True
            self.alert(SafetyAlert.LEVEL_DANGER, 'CELL_INTRUSION', near,
                       f'분류 셀(로봇팔 구역) 작업자 침입 ({near:.1f} m) — 분류 일시정지', force=True)
            if self.sort_stop_cli.service_is_ready():
                self.sort_stop_cli.call_async(Trigger.Request())
        elif not intruded and self.cell_intrusion:
            self.cell_intrusion = False
            self.alert(SafetyAlert.LEVEL_INFO, 'CELL_INTRUSION', -1.0,
                       '분류 셀 작업자 이탈 — 안전 구역 해제', force=True)

    def camera_lost(self):
        """영상이 끊겼는지. 시뮬레이션 시간으로 비교하고, 라이다도 안 오면 벽시계로."""
        if self.last_image_stamp is None:
            return True                                     # 아직 한 장도 못 받음
        if self.last_scan_stamp is not None and self.last_scan_stamp - self.last_image_stamp > self.p('camera_timeout'):
            return True
        return time.monotonic() - self.last_image_t > self.p('camera_timeout_wall')

    def on_estop(self, msg):
        if msg.data == self.e_stop:
            return
        self.e_stop = msg.data
        self.alert(SafetyAlert.LEVEL_DANGER if msg.data else SafetyAlert.LEVEL_INFO, 'ESTOP', -1.0,
                   '비상정지 눌림 — 지게차 정지' if msg.data else '비상정지 해제', force=True)

    # ------------------------------------------------------------------ 거리
    def bearing(self, u, width):
        """화소 열 u → 카메라 정면 기준 각도 [rad], 왼쪽 +."""
        fx = (width / 2) / math.tan(self.p('camera_hfov') / 2)
        return math.atan2(-(u - width / 2), fx)

    def person_distance(self, a_lo, a_hi, cam):
        """(거리, 출처). 카메라 발끝 추정과 맞는 라이다 빔을 고른다 (사람 앞 물체를 사람으로 읽지 않게)."""
        beams = self.lidar_all(a_lo, a_hi)
        if cam is None:                                   # 발이 화면 밖 = 가까움 → 라이다 최솟값 (안전 쪽)
            # 라이다에도 안 잡히면(발목이 빔 사이) 가까운 사람으로 본다: 처음엔 '거리 모름 → 감속'이라 0.55초 늦게 멈췄음
            return (min(beams), '라이다') if beams else (self.p('near_stop_distance'), '가까움')
        if beams:
            r = min(beams, key=lambda b: abs(b - cam))
            if abs(r - cam) <= max(self.p('match_tolerance'), 0.35 * cam):
                return r, '라이다'
        return cam, '카메라'

    def lidar_all(self, a_lo, a_hi):
        scan = self.scan
        if scan is None:
            return []
        i0 = max(0, int(math.floor((a_lo - scan.angle_min) / scan.angle_increment)))
        i1 = min(len(scan.ranges) - 1, int(math.ceil((a_hi - scan.angle_min) / scan.angle_increment)))
        return [r for r in scan.ranges[i0:i1 + 1] if math.isfinite(r) and scan.range_min <= r <= scan.range_max]

    def lidar_values(self, a_lo, a_hi):
        """디버그용: 그 각도 범위 라이다 값 (가까운 순 5개)."""
        scan = self.scan
        if scan is None:
            return []
        i0 = max(0, int(math.floor((a_lo - scan.angle_min) / scan.angle_increment)))
        i1 = min(len(scan.ranges) - 1, int(math.ceil((a_hi - scan.angle_min) / scan.angle_increment)))
        return sorted(round(r, 2) for r in scan.ranges[i0:i1 + 1] if math.isfinite(r))[:5]

    def ground_distance(self, u_foot, v_foot, height, width):
        """발끝 화소 (u, v) → 라이다 기준 바닥 거리. 발이 화면 아래로 잘렸으면 None (= 가까움).
        광선을 카메라 기울기만큼 돌려 바닥(높이 0)과 만나는 점을 구한다. 처음엔 정면 성분만 써서
        화면 가장자리(±50°) 사람이 실제의 약 60 %로 나왔음 (5.1 m → 2.9 m, 2026-12-02)."""
        if v_foot >= height - 2:
            return None
        f = (width / 2) / math.tan(self.p('camera_hfov') / 2)
        xr, yr = (u_foot - width / 2) / f, (v_foot - height / 2) / f      # 오른쪽 +, 아래 +
        p = self.p('camera_pitch')
        down = math.sin(p) + yr * math.cos(p)                             # 광선의 아래 방향 성분
        if down <= 0.02:
            return 30.0                                                   # 수평선 근처 = 아주 멂
        t = self.p('camera_height') / down
        gx = self.p('camera_x') + t * (math.cos(p) - yr * math.sin(p))    # base_link 기준 바닥 점
        gy = -t * xr
        return math.hypot(gx - self.p('lidar_x'), gy)

    # ------------------------------------------------------------------ 한 번 판단
    def step(self):
        self._step()
        # 판단을 끝까지 마쳤을 때만 보냄: 추론이 멈추거나 예외로 노드가 죽으면 끊겨 관문이 지게차를 세움
        self.hb_pub.publish(Bool(data=True))

    def _step(self):
        self.check_duty()
        with self.lock:
            msg, self.image = self.image, None
            cam_lost = self.camera_lost()
        if msg is None:
            yld = self.crosswalk(self.robot_pose(), [])
            side = self.passing(self.robot_pose(), None)
            self.update(yld or cam_lost, yld or cam_lost or side, [], crosswalk=yld, cam_lost=cam_lost)
            return
        img = self.bridge.imgmsg_to_cv2(msg, 'rgb8')
        h, w = img.shape[:2]
        res = self.model.predict(img[:, :, ::-1], conf=self.conf, classes=[0], device=self.device, verbose=False)[0]
        people = []
        boxes = res.boxes.xyxy.cpu().numpy() if res.boxes is not None else np.zeros((0, 4))
        kps = res.keypoints.xy.cpu().numpy() if res.keypoints is not None else None
        kconf = res.keypoints.conf.cpu().numpy() if res.keypoints is not None and res.keypoints.conf is not None else None
        pose = self.robot_pose()
        for i, (x1, y1, x2, y2) in enumerate(boxes):
            cx, half = (x1 + x2) / 2, (x2 - x1) * 0.3
            a_hi, a_lo = self.bearing(cx - half, w), self.bearing(cx + half, w)
            d, src = self.person_distance(a_lo, a_hi, self.ground_distance(cx, y2, h, w))
            ang = self.bearing(cx, w)
            rel = None
            if self.head is not None and kconf is not None:
                rel, p_fall = self.head(kps[i], kconf[i], (x1, y1, x2, y2))
                # 옆이 잘려 발·다리만 보이는 세로 상자는 '키가 작다 = 누웠다'로 나옴 → 판단하지 않음 (누운 사람은 잘려도 가로로 김)
                fallen = p_fall > 0.5 and not ((x1 < 4 or x2 > w - 4) and x2 - x1 < y2 - y1)
            else:
                fallen = self.is_fallen(kps[i] if kps is not None else None,
                                        kconf[i] if kconf is not None else None, x2 - x1, y2 - y1,
                                        edge=x1 < 4 or x2 > w - 4) or self.too_low(y1, y2, cx, h, w)
            fallen = fallen and d is not None and d <= self.p('fallen_range') and not self.at_arm(pose, d, ang)
            back = rel is not None and not fallen and abs(math.degrees(rel)) > self.p('back_angle')
            kp_i = kps[i] if kps is not None else None
            kc_i = kconf[i] if kconf is not None else None
            if d is None:
                people.append(dict(d=None, ang=ang, on_path=False, fallen=fallen, back=False, rel=rel, box=(x1, y1, x2, y2), src='-', kp=kp_i, kc=kc_i))
                continue
            px = self.p('lidar_x') + d * math.cos(ang)          # base_link 기준 사람 위치
            py = d * math.sin(ang)
            on_path = px > 0 and abs(py) <= self.p('half_width') + self.p('path_margin')
            people.append(dict(d=d, ang=ang, on_path=on_path, fallen=fallen, back=back, rel=rel,
                               ahead=px > 0 and abs(py) < 2.5, box=(x1, y1, x2, y2), src=src,
                               conf=float(res.boxes.conf[i]), cam=self.ground_distance(cx, y2, h, w),
                               beams=self.lidar_values(a_lo, a_hi), kp=kp_i, kc=kc_i))

        self.fallen_prev = self.confirm(people, 'fallen', self.fallen_prev,
                                        self.p('fallen_frames' if self.on_duty else 'fallen_frames_idle'))
        self.back_prev = self.confirm(people, 'back', self.back_prev, self.p('unaware_frames'))
        stop = slow = False
        worst = None
        for pp in people:
            d = pp['d']
            if d is None:
                slow = True                                     # 사람은 보이는데 거리를 모름 → 감속만
                continue
            if (pp['on_path'] and d <= self.p('unaware_stop' if pp['back'] else 'stop_distance')) or d <= self.p('near_stop_distance') \
                    or (pp['fallen'] and d <= self.p('slow_distance')):
                stop = True
            if d <= self.p('slow_distance') or (pp['back'] and pp['ahead'] and d <= self.p('unaware_slow')):
                slow = True
            if pp['back'] and pp['ahead'] and d <= self.p('unaware_slow') and self.v > 0.1 and self.p('horn_period') > 0 \
                    and time.monotonic() - self.horn_t > self.p('horn_period'):
                self.horn_t = time.monotonic()
                self.horn_pub.publish(Empty())
                self.get_logger().info(f'지게차를 못 보는 사람 {d:.1f} m → 경적')
            if worst is None or (not pp['fallen'], d) < (not worst['fallen'], worst['d']):      # 쓰러진 사람 먼저, 그다음 가까운 순
                worst = pp
        if stop and not self.stop_active and self.p('debug'):
            for pp in people:
                self.get_logger().warn(
                    f"[디버그] 정지 원인 후보: 상자 {[int(v) for v in pp['box']]} 신뢰도 {pp.get('conf', 0):.2f} "
                    f"각도 {math.degrees(pp['ang']):+.0f}° 거리 {pp['d']} ({pp['src']}) 카메라 추정 {pp.get('cam')} "
                    f"라이다 {pp.get('beams')} 경로 위 {pp['on_path']} 쓰러짐 {pp['fallen']}")
            if self.p('debug_dir'):
                import cv2
                os.makedirs(self.p('debug_dir'), exist_ok=True)
                cv2.imwrite(os.path.join(self.p('debug_dir'), f'stop_{time.time():.1f}.jpg'), res.plot())
        yld = self.crosswalk(pose, people)
        if self.p('trace_file'):
            with open(self.p('trace_file'), 'a') as f:
                ps = ' '.join(f"[{pp['d'] if pp['d'] is None else round(pp['d'], 2)} {pp['src']} {math.degrees(pp['ang']):+.0f}° "
                              f"{'경로' if pp['on_path'] else '-'} 신뢰도 {pp.get('conf', 0):.2f} 카메라 "
                              f"{None if pp.get('cam') is None else round(pp['cam'], 2)}]" for pp in people)
                tr = ' '.join(f"(y {t['y']:.1f} vy {t['vy']:+.1f} n{t['n']})" for t in self.cw_tracks)
                f.write(f"{time.time():.2f} 정지 {int(stop)} 양보 {int(yld)} v {self.v:.2f} 위치 "
                        f"{'-' if pose is None else f'({pose[0]:.2f},{pose[1]:.2f},{math.degrees(pose[2]):.0f}°)'} "
                        f"사람 {len(people)} {ps} 추적 {tr}\n")
        side = self.passing(pose, people)
        with self.lock:
            self.last_people = list(people)
        self.update(stop or yld, slow or yld or side, people, worst, crosswalk=yld)
        if not self.device.startswith('cuda') and self.img_pub.get_subscription_count() > 0:
            self.publish_image(res, msg, people)

    # ------------------------------------------------------------------ 횡단보도 양보
    def robot_pose(self):
        """지도 위 지게차 (x, y, yaw) — AMCL이 만든 TF. 없으면 None."""
        try:
            t = self.tf.lookup_transform('map', 'base_link', rclpy.time.Time())
        except Exception:
            return None
        q = t.transform.rotation
        return (t.transform.translation.x, t.transform.translation.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def at_arm(self, pose, d, ang):
        """라이다에서 그 위치까지 이은 선이 로봇팔(지도 원점) 옆을 지나는지. 옆으로 뻗은 팔을 누운 사람으로 본 일이 있음 (2026-12-16).
        팔은 공중에 떠 있어 거리가 팔보다 멀게 나오므로(실제 2.2 m → 4.3 m) 위치만이 아니라 사이를 봄."""
        if pose is None:
            return False
        c, s = math.cos(pose[2]), math.sin(pose[2])
        lx, ly = pose[0] + self.p('lidar_x') * c, pose[1] + self.p('lidar_x') * s
        ux, uy = math.cos(pose[2] + ang), math.sin(pose[2] + ang)
        k = max(0.0, min(d, -(lx * ux + ly * uy)))                # 선 위에서 팔에 가장 가까운 곳까지 거리
        return math.hypot(lx + k * ux, ly + k * uy) < self.p('arm_radius')

    def crosswalk(self, pose, people):
        """횡단보도 사람을 추적하고, 지금 들어가면 안 되면 True."""
        now = time.monotonic()
        cw = self.cw
        self.cw_tracks = [t for t in self.cw_tracks if now - t['t'] < self.p('crosswalk_track_time')]
        if pose is None:
            return False
        xr, yr, th = pose
        c, s_ = math.cos(th), math.sin(th)
        # 1) 관측 → 지도 좌표 → 횡단보도 안이면 추적에 반영
        for pp in people:
            if pp['d'] is None:
                continue
            px, py = self.p('lidar_x') + pp['d'] * math.cos(pp['ang']), pp['d'] * math.sin(pp['ang'])
            xm, ym = xr + c * px - s_ * py, yr + s_ * px + c * py
            if not (cw['x_min'] - 0.6 <= xm <= cw['x_max'] + 0.6 and cw['y_min'] - 0.5 <= ym <= cw['y_max'] + 0.5):
                continue
            best = None
            for t in self.cw_tracks:
                yp = t['y'] + t['vy'] * (now - t['t'])
                if abs(yp - ym) < 1.5 and (best is None or abs(yp - ym) < abs(best['y'] + best['vy'] * (now - best['t']) - ym)):
                    best = t
            if best is None:
                self.cw_tracks.append(dict(y=ym, vy=0.0, n=1, t=now))
            else:
                dt = max(now - best['t'], 0.05)
                v = max(-1.5, min(1.5, (ym - best['y']) / dt))
                best['vy'] = v if best['n'] == 1 else 0.6 * best['vy'] + 0.4 * v
                best['y'], best['n'], best['t'] = ym, best['n'] + 1, now
        # 2) 횡단보도로 들어가려는 중인가: 앞으로 움직이는 중(또는 이미 대기 중)이고 진행 방향이 x축에서 60° 안쪽일 때만.
        #    제자리 회전 중 잠깐 횡단보도 쪽을 향한 것은 제외 (출고장 앞에서 잘못 멈춘 일, 2026-12-02)
        if abs(c) < 0.5 or not (self.v > 0.05 or self.yield_active):
            return False
        tip_x = xr + 1.1 * c
        d_enter = (cw['x_min'] - tip_x) / c if c > 0 else (tip_x - cw['x_max']) / (-c)
        if not (0.0 <= d_enter <= self.p('crosswalk_approach')):
            return False
        x_mid = (cw['x_min'] + cw['x_max']) / 2
        y_cross = yr + (s_ / c) * (x_mid - xr)                       # 지게차가 횡단보도를 지날 y
        width = cw['x_max'] - cw['x_min']
        horizon = (d_enter + width + 1.6 + 0.6) / self.p('crossing_speed') + 1.0
        band = 0.3 + 0.8                                             # 지게차 반폭 + 여유
        for t in self.cw_tracks:
            age = now - t['t']
            vy = t['vy'] if t['n'] >= 2 else math.copysign(self.p('person_speed'), y_cross - t['y'])
            for k in range(int(horizon / 0.2) + 1):
                yp = t['y'] + vy * (age + k * 0.2)
                yp = max(cw['y_min'], min(cw['y_max'], yp))
                if abs(yp - y_cross) < band:
                    return True
        return False

    def confirm(self, people, key, prev, need):
        """같은 자리에서 need번 연속으로 보일 때만 인정 (한 장짜리 오탐 거르기). people의 key 값을 고쳐 쓰고 이번 기록을 돌려줌."""
        now = []
        for pp in people:
            if pp[key]:
                x, y = (pp['box'][0] + pp['box'][2]) / 2, (pp['box'][1] + pp['box'][3]) / 2
                n = 1 + max((c for a, b, c in prev if math.hypot(a - x, b - y) < 120), default=0)
                now.append((x, y, n))
                pp[key] = n >= need
        # 한 장 놓쳐도 처음부터 다시 세지 않고 2만 깎음 (누운 사람이 깜빡이며 보일 때, 2026-12-16)
        now += [(a, b, c - 2) for a, b, c in prev if c > 2 and all(math.hypot(a - x, b - y) >= 120 for x, y, _ in now)]
        return now

    def passing(self, pose, people):
        """화각 밖으로 나간 사람이 아직 옆·뒤 가까이 있으면 True (감속 유지). people=None이면 새 영상 없음."""
        now = time.monotonic()
        if pose is None:
            return False
        xr, yr, th = pose
        c, s = math.cos(th), math.sin(th)
        keep = []
        for x, y, t in self.side_people:
            if now - t > self.p('side_time'):
                continue
            u, v = (x - xr) * c + (y - yr) * s, -(x - xr) * s + (y - yr) * c
            u_cam = u - self.p('camera_x')
            in_view = u_cam > 0.3 and abs(math.atan2(v, u_cam)) < self.p('camera_hfov') / 2 - 0.1
            # 화각 안인데 이번에 안 보였으면 그 자리에 없는 것 → 잊음 (보였으면 아래에서 새로 넣음)
            if people is None or not in_view:
                keep.append((x, y, t, in_view))
        side = any(not iv and math.hypot(x - xr, y - yr) < self.p('side_distance') for x, y, _, iv in keep)
        self.side_people = [k[:3] for k in keep]
        for pp in people or []:
            if pp['d'] is not None and pp['d'] < self.p('side_distance') + 1.0:
                px, py = self.p('lidar_x') + pp['d'] * math.cos(pp['ang']), pp['d'] * math.sin(pp['ang'])
                x, y = xr + c * px - s * py, yr + s * px + c * py
                self.side_people = [q for q in self.side_people if math.hypot(q[0] - x, q[1] - y) > 1.0]
                self.side_people.append((x, y, now))
        return side

    def too_low(self, y1, y2, cx, h, w):
        """발끝 거리에 키 1.7 m로 서 있을 때 보여야 할 높이의 절반도 안 되면 True.
        지게차 쪽으로 길게 누우면 어깨–엉덩이 선이 화면에서 세로라 기울기로는 못 찾음 (2026-12-11 시험)."""
        g = self.ground_distance(cx, y2, h, w)
        if g is None or g > 6.0:
            return False                                     # 발이 화면 밖이거나, 멀어서 화소가 모자람
        f, p, H = (w / 2) / math.tan(self.p('camera_hfov') / 2), self.p('camera_pitch'), self.p('camera_height')
        down = math.sin(p) + (y2 - h / 2) / f * math.cos(p)
        fwd = H / down * (math.cos(p) - (y2 - h / 2) / f * math.sin(p))          # 발끝까지 앞쪽 거리
        depth = fwd * math.cos(p) + (H - 1.7) * math.sin(p)
        head = h / 2 + f * ((H - 1.7) * math.cos(p) - fwd * math.sin(p)) / max(depth, 0.1)
        return y2 - y1 < 0.5 * (y2 - max(head, 0.0))

    def is_fallen(self, kp, kc, bw, bh, edge=False):
        if kp is not None and kc is not None:
            idx = [KP_L_SHOULDER, KP_R_SHOULDER, KP_L_HIP, KP_R_HIP]
            if all(kc[j] > 0.5 for j in idx):
                sx, sy = (kp[KP_L_SHOULDER] + kp[KP_R_SHOULDER]) / 2
                hx, hy = (kp[KP_L_HIP] + kp[KP_R_HIP]) / 2
                tilt = math.degrees(math.atan2(abs(sx - hx), abs(sy - hy) + 1e-6))
                return tilt > self.p('fallen_angle')
        return not edge and bw > bh * 1.3

    # ------------------------------------------------------------------ 내보내기
    def update(self, stop_cond, slow_cond, people, worst=None, crosswalk=False, cam_lost=False):
        now = time.monotonic()
        if stop_cond:
            self.last_stop_cond = now
        if slow_cond or stop_cond:
            self.last_slow_cond = now
        stop = stop_cond or (self.stop_active and now - self.last_stop_cond < self.p('clear_time'))
        slow = slow_cond or stop or (self.slow_active and now - self.last_slow_cond < self.p('clear_time'))

        if stop != self.stop_active:
            self.stop_active = stop
            self.stop_pub.publish(Bool(data=stop))
            why = '카메라 끊김' if cam_lost else '횡단보도에 사람' if crosswalk else '사람 가까움'
            self.get_logger().warn(f'{why} → 정지' if stop else '정지 해제')
        if slow != self.slow_active:
            self.slow_active = slow
            lim = SpeedLimit()
            lim.percentage = True
            lim.speed_limit = float(self.p('slow_percent')) if slow else 0.0     # 0 = 제한 없음 (Nav2 규칙)
            self.limit_pub.publish(lim)
            self.get_logger().info(f'감속 {self.p("slow_percent"):.0f} %' if slow else '감속 해제')

        if cam_lost != self.cam_lost_active:
            self.cam_lost_active = cam_lost
            if cam_lost:
                self.get_logger().error(f'전방 카메라 영상이 끊김 (시뮬레이션 시간 {self.p("camera_timeout"):.1f}초 넘게) → 정지')
            else:
                self.get_logger().info('전방 카메라 영상 다시 옴')
        if cam_lost:
            self.alert(SafetyAlert.LEVEL_DANGER, 'CAMERA_LOST', -1.0, '전방 카메라 영상 끊김 — 사람을 볼 수 없어 정지')
            return
        if crosswalk != self.yield_active:
            self.yield_active = crosswalk
            self.get_logger().warn('횡단보도에 사람 → 앞에서 대기' if crosswalk else '횡단보도 비었음 → 진행')
        if crosswalk and not (worst is not None and worst['fallen']):      # 쓰러진 사람 알림이 먼저 (횡단보도 대기에 24초 가렸음)
            self.alert(SafetyAlert.LEVEL_DANGER, 'PERSON_ON_PATH', -1.0, '횡단보도에 사람 — 건널 때까지 대기')
            return
        if not self.on_duty and (worst is None or not worst['fallen']):
            return                                              # 대기 중: 쓰러진 사람만 알림
        if worst is not None:
            d = worst['d']
            where = '경로 위' if worst['on_path'] else ('왼쪽' if worst['ang'] > 0 else '오른쪽')
            if worst['fallen']:
                self.alert(SafetyAlert.LEVEL_DANGER, 'PERSON_FALLEN', d, f'쓰러진 사람 {d:.1f} m ({where})' + (' — 정지' if stop else ''))
            elif stop:
                kind = 'PERSON_ON_PATH' if worst['on_path'] else 'PERSON_NEAR'
                self.alert(SafetyAlert.LEVEL_DANGER, kind, d, f'사람 {d:.1f} m ({where}) — 정지')
            elif slow and worst['back'] and worst['ahead'] and d <= self.p('unaware_slow'):
                self.alert(SafetyAlert.LEVEL_CAUTION, 'PERSON_UNAWARE', d, f'지게차를 못 보는 사람 {d:.1f} m ({where}) — 감속, 경적')
            elif slow and d <= self.p('slow_distance'):
                self.alert(SafetyAlert.LEVEL_CAUTION, 'PERSON_NEAR', d, f'사람 {d:.1f} m ({where}) — 감속 {self.p("slow_percent"):.0f} %')
            elif slow:      # 보이는 사람은 멀지만, 방금 화면 밖으로 나간 사람이 있거나 거리를 모르는 사람이 있음
                self.alert(SafetyAlert.LEVEL_CAUTION, 'PERSON_NEAR', -1.0, f'가까이에 사람 (화면 밖이거나 거리 모름) — 감속 {self.p("slow_percent"):.0f} %')
        elif not stop and not slow and self.last_alert[0] not in (None, SafetyAlert.LEVEL_INFO) and not self.e_stop:
            self.alert(SafetyAlert.LEVEL_INFO, 'PERSON_NEAR', -1.0, '주변에 사람 없음 — 정상 주행')

    def alert(self, level, kind, dist, text, force=False):
        """같은 (단계, 종류)면 2초에 한 번만 (화면 경보 이력이 넘치지 않게)."""
        now = time.monotonic()
        lv, kd, t = self.last_alert
        if not force and lv == level and kd == kind and now - t < 2.0:
            return
        self.last_alert = (level, kind, now)
        m = SafetyAlert()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_link'
        m.level, m.type, m.distance, m.message = level, kind, float(dist), text
        self.alert_pub.publish(m)

    def publish_live_image(self, msg, people):
        """GPU PC용: 5 Hz 추론 결과를 유지하면서 카메라 원본 프레임마다 실시간으로 덧그려 발행."""
        import cv2
        SKELETON = (
            (0, 1), (0, 2), (1, 3), (2, 4),
            (5, 6), (5, 7), (7, 9), (6, 8), (8, 10),
            (5, 11), (6, 12), (11, 12),
            (11, 13), (13, 15), (12, 14), (14, 16),
        )
        img = self.bridge.imgmsg_to_cv2(msg, 'bgr8').copy()
        for pp in people:
            x1, y1, x2, y2 = [int(v) for v in pp['box']]
            color = (0, 0, 230) if (pp['on_path'] and pp['d'] is not None and pp['d'] <= self.p('stop_distance')) else (0, 180, 255)
            cv2.rectangle(img, (x1, y1), (x2, y2), color, 2)
            kp, kc = pp.get('kp'), pp.get('kc')
            if kp is not None and kc is not None:
                for a, b in SKELETON:
                    if a < len(kp) and b < len(kp) and kc[a] > 0.35 and kc[b] > 0.35:
                        pa, pb = (int(kp[a][0]), int(kp[a][1])), (int(kp[b][0]), int(kp[b][1]))
                        if pa != (0, 0) and pb != (0, 0):
                            cv2.line(img, pa, pb, (0, 230, 180), 2, cv2.LINE_AA)
                for j in range(len(kp)):
                    if kc[j] > 0.35:
                        pt = (int(kp[j][0]), int(kp[j][1]))
                        if pt != (0, 0):
                            cv2.circle(img, pt, 3, (0, 255, 255), -1, cv2.LINE_AA)
            label = f"{pp['d']:.1f} m ({pp['src']})" if pp['d'] is not None else '거리 모름'
            if pp.get('rel') is not None:
                label += ' FALLEN' if pp['fallen'] else ' BACK' if pp['back'] else ''
            cv2.putText(img, label.replace('라이다', 'lidar').replace('카메라', 'cam').replace('거리 모름', '?'),
                        (x1, max(15, y1 - 10)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
        state = 'IDLE' if not self.on_duty else 'STOP' if self.stop_active else ('SLOW' if self.slow_active else 'OK')
        cv2.putText(img, state, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 1.0,
                    (0, 0, 230) if state == 'STOP' else ((0, 180, 255) if state == 'SLOW' else (0, 200, 0)), 2)
        out = self.bridge.cv2_to_imgmsg(img, 'bgr8')
        out.header = msg.header
        self.img_pub.publish(out)

    def publish_image(self, res, msg, people):
        import cv2
        img = res.plot()                                # BGR, 상자·뼈대
        for pp in people:
            x1, y1 = int(pp['box'][0]), int(pp['box'][1])
            label = f"{pp['d']:.1f} m ({pp['src']})" if pp['d'] is not None else '거리 모름'
            color = (0, 0, 230) if (pp['on_path'] and pp['d'] is not None and pp['d'] <= self.p('stop_distance')) else (0, 180, 255)
            if pp.get('rel') is not None:
                label += ' FALLEN' if pp['fallen'] else ' BACK' if pp['back'] else ''
            cv2.putText(img, label.replace('라이다', 'lidar').replace('카메라', 'cam').replace('거리 모름', '?'),
                        (x1, max(15, y1 - 22)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
        state = 'IDLE' if not self.on_duty else 'STOP' if self.stop_active else ('SLOW' if self.slow_active else 'OK')
        cv2.putText(img, state, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 1.0,
                    (0, 0, 230) if state == 'STOP' else ((0, 180, 255) if state == 'SLOW' else (0, 200, 0)), 2)
        out = self.bridge.cv2_to_imgmsg(img, 'bgr8')
        out.header = msg.header
        self.img_pub.publish(out)


def main():
    rclpy.init()
    node = SafetyMonitor()
    ex = MultiThreadedExecutor(num_threads=2)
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
