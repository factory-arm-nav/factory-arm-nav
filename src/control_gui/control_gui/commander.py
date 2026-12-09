"""지게차 명령: Nav2 목적지 보내기·취소, 순회, 초기 위치 다시 잡기, 반출 미션(FetchZone) 보내기·취소.

반출 미션은 관제 GUI 말고도 에이전트·터미널에서 시작될 수 있다. 그래서 GUI가 보낸 목표만 보지 않고
액션의 상태·피드백 토픽(/forklift/fetch_zone/_action/status, feedback)을 구독해 누가 시작했든 진행을 보여 준다.

RosQtBridge가 만든 ROS 노드(백그라운드 스레드에서 돎)를 같이 쓴다.
결과·진행 상황은 Qt 시그널로 화면에 보낸다.
"""
import math
import time

from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from factory_interfaces.action import FetchZone
from factory_interfaces.msg import Interlock
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from PySide6.QtCore import QObject, Signal
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_action_status_default

STATUS_NAME = {GoalStatus.STATUS_SUCCEEDED: '도착', GoalStatus.STATUS_ABORTED: '실패(중단됨)',
               GoalStatus.STATUS_CANCELED: '취소됨'}
FETCH_ACTION = '/forklift/fetch_zone'
FETCH_ACTIVE = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING)
FETCH_END_NAME = {GoalStatus.STATUS_SUCCEEDED: '완료', GoalStatus.STATUS_ABORTED: '실패',
                  GoalStatus.STATUS_CANCELED: '취소됨'}


def _quat(yaw):
    return math.sin(yaw / 2), math.cos(yaw / 2)


class ForkliftCommander(QObject):
    nav_started = Signal(str)                     # 목적지 이름
    nav_feedback = Signal(float, float, int)      # 남은 거리 [m], 예상 남은 시간 [s], 복구 횟수
    nav_finished = Signal(str, str)               # 목적지 이름, 결과
    nav_server = Signal(bool)                     # Nav2 주행 준비 여부 (bt_navigator가 '활성' 상태일 때만 True)
    tour_progress = Signal(int, int)              # 현재 번째, 전체
    fetch_server = Signal(bool)                   # 반출 미션 서버가 떠 있는지
    fetch_active = Signal(bool)                   # 반출 미션이 진행 중인지 (누가 시작했든)
    fetch_feedback = Signal(str, float)           # 단계(TO_ZONE …), 진행률 0~1
    fetch_finished = Signal(str, bool, str)       # 색(GUI가 보낸 것만, 아니면 ''), 성공 여부, 결과 글
    interlock = Signal(object)                    # factory_interfaces/Interlock (D-122)

    def __init__(self, bridge):
        super().__init__()
        self._bridge = bridge
        self._node = None
        self._goal_handle = None
        self._result_future = None
        self._goal_name = ''
        self._tour = []
        self._tour_total = 0
        self._fetch_active = False
        self._fetch_seen = {}          # goal_id → 마지막 상태 (끝난 것을 한 번만 알리려고)
        self._fetch_own = {}           # GUI가 보낸 goal_id → 색

    def start(self):
        """bridge.start() 다음에 부른다 (노드가 있어야 함)."""
        n = self._bridge.node
        self._node = n
        self._client = ActionClient(n, NavigateToPose, 'navigate_to_pose')
        self._init_pub = n.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
        # 액션 서버가 '보이기만' 하는 건 준비가 아님(설정 중에도 보임) → bt_navigator 상태가 '활성'인지 물어본다
        self._state_client = n.create_client(GetState, 'bt_navigator/get_state')
        self._state_pending = False
        self._state_sent = 0.0
        n.create_timer(1.0, self._check_ready)
        # 반출 미션
        self._fetch = ActionClient(n, FetchZone, FETCH_ACTION)
        self._fetch_cancel = n.create_client(CancelGoal, FETCH_ACTION + '/_action/cancel_goal')
        n.create_subscription(GoalStatusArray, FETCH_ACTION + '/_action/status', self._on_fetch_status,
                              qos_profile_action_status_default)
        n.create_subscription(FetchZone.Impl.FeedbackMessage, FETCH_ACTION + '/_action/feedback',
                              lambda m: self.fetch_feedback.emit(m.feedback.stage, float(m.feedback.progress)), 10)
        # 인터록: 지게차가 작업 중인 통로의 팔레트 (잠금 값이라 늦게 켠 화면도 받게 TRANSIENT_LOCAL)
        n.create_subscription(Interlock, '/forklift/interlock', lambda m: self.interlock.emit(m),
                              QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                         reliability=ReliabilityPolicy.RELIABLE))

    def _check_ready(self):
        self.fetch_server.emit(self._fetch.server_is_ready())
        if not (self._client.server_is_ready() and self._state_client.service_is_ready()):
            self.nav_server.emit(False)
            return
        # 답을 기다리는 중이면 건너뛰되, 3초 넘게 답이 없으면 다시 묻는다: 시뮬레이션을 끄는 순간 보낸 질문은
        # 답이 영영 오지 않아, 그대로 두면 [다시 시작] 뒤 Nav2가 준비돼도 계속 '켜는 중'으로 남음 (2026-12-07 자동 점검)
        if self._state_pending and time.time() - self._state_sent < 3.0:
            return
        self._state_pending = True
        self._state_sent = time.time()
        fut = self._state_client.call_async(GetState.Request())

        def done(f):
            self._state_pending = False
            try:
                active = f.result().current_state.id == State.PRIMARY_STATE_ACTIVE
            except Exception:
                active = False
            self.nav_server.emit(active)
        fut.add_done_callback(done)

    # ---- Nav2 목적지 ----
    def go_to(self, name: str, x: float, y: float, yaw: float):
        if not self._client.server_is_ready():
            self.nav_finished.emit(name, 'Nav2가 준비되지 않음 (시뮬레이션 탭에서 시작)')
            return
        goal = NavigateToPose.Goal()
        ps = PoseStamped()
        ps.header.frame_id = 'map'
        ps.header.stamp = self._bridge.sim_stamp()   # 시뮬레이션 시각 (노드 시계는 벽시계)
        ps.pose.position.x, ps.pose.position.y = float(x), float(y)
        ps.pose.orientation.z, ps.pose.orientation.w = _quat(yaw)
        goal.pose = ps
        self._goal_name = name
        self.nav_started.emit(name)
        fut = self._client.send_goal_async(goal, feedback_callback=self._on_feedback)
        fut.add_done_callback(self._on_goal_response)
        self._goal_sent_future = fut

    def check_no_response(self):
        """목표를 보냈는데 답(수락·거절)이 없으면 True. 화면 쪽에서 5초 뒤에 부른다."""
        f = getattr(self, '_goal_sent_future', None)
        return f is not None and not f.done()

    def _on_goal_response(self, fut):
        gh = fut.result()
        if not gh.accepted:
            self.nav_finished.emit(self._goal_name, '거절됨 (Nav2가 아직 준비 중이거나 갈 수 없는 곳)')
            self._next_tour()
            return
        self._goal_handle = gh
        self._result_future = gh.get_result_async()
        self._result_future.add_done_callback(self._on_result)

    def _on_feedback(self, msg):
        fb = msg.feedback
        eta = fb.estimated_time_remaining.sec + fb.estimated_time_remaining.nanosec * 1e-9
        self.nav_feedback.emit(fb.distance_remaining, eta, fb.number_of_recoveries)

    def _on_result(self, fut):
        status = fut.result().status
        self._goal_handle = None
        self.nav_finished.emit(self._goal_name, STATUS_NAME.get(status, f'상태 {status}'))
        if status == GoalStatus.STATUS_CANCELED:
            self._tour = []
        else:
            self._next_tour()

    def cancel(self):
        """주행 취소. 취소 요청의 답을 기다릴 수 있게 future를 돌려준다(없으면 None)."""
        self._tour = []
        fut = None
        if self._goal_handle is not None:
            fut = self._goal_handle.cancel_goal_async()
            self._goal_handle = None
        return fut

    def cancel_and_wait(self, timeout: float = 1.5):
        """끝낼 때 쓰는 취소: 답이 올 때까지 잠깐 기다린다(먼저 노드를 없애면 오류)."""
        result_fut = self._result_future
        fut = self.cancel()
        t0 = time.time()
        # 취소 답과, 그 뒤에 오는 '결과(취소됨)' 답까지 받은 뒤에 노드를 없애야 오류가 안 남
        for f in (fut, result_fut):
            while f is not None and not f.done() and time.time() - t0 < timeout:
                time.sleep(0.05)

    # ---- 순회: 여러 목적지를 차례로 ----
    def start_tour(self, stops):
        """stops: [(이름, x, y, yaw), ...]"""
        self._tour = list(stops)
        self._tour_total = len(stops)
        self._next_tour()

    def clear_tour(self):
        self._tour = []
        self.tour_progress.emit(0, 0)

    def _next_tour(self):
        if not self._tour:
            return
        name, x, y, yaw = self._tour.pop(0)
        self.tour_progress.emit(self._tour_total - len(self._tour), self._tour_total)
        self.go_to(name, x, y, yaw)

    # ---- 반출 미션 (FetchZone) ----
    def fetch(self, color: str):
        """color: BLUE / RED / GREEN / YELLOW. 결과는 fetch_finished로 알림."""
        if not self._fetch.server_is_ready():
            self.fetch_finished.emit(color, False, '반출 미션 서버가 없음')
            return
        self.cancel()                          # GUI가 보낸 주행·순회가 있으면 먼저 멈춤
        fut = self._fetch.send_goal_async(FetchZone.Goal(color=color))

        def accepted(f):
            gh = f.result()
            if not gh.accepted:
                self.fetch_finished.emit(color, False, '거절됨 (다른 반출 미션 진행 중이거나 모르는 색)')
                return
            self._fetch_own[bytes(gh.goal_id.uuid)] = color

            def done(rf):
                r = rf.result()
                ok = r.status == GoalStatus.STATUS_SUCCEEDED and r.result.success
                text = FETCH_END_NAME.get(r.status, f'상태 {r.status}')
                if r.result.error:
                    text += f' — {r.result.error}'
                self.fetch_finished.emit(color, ok, text)
            gh.get_result_async().add_done_callback(done)
        fut.add_done_callback(accepted)

    def cancel_fetch(self):
        """진행 중인 반출 미션을 모두 취소 (에이전트·터미널이 시작한 것도). goal_id·시각이 0이면 '전부 취소'."""
        if self._fetch_cancel.service_is_ready():
            self._fetch_cancel.call_async(CancelGoal.Request())

    def _on_fetch_status(self, msg):
        active = False
        for st in msg.status_list:
            gid = bytes(st.goal_info.goal_id.uuid)
            if st.status in FETCH_ACTIVE:
                active = True
            elif gid not in self._fetch_own and self._fetch_seen.get(gid) in FETCH_ACTIVE:
                # GUI가 보내지 않은 미션이 끝남 → 결과 글은 모르므로 상태만 알림
                self.fetch_finished.emit('', st.status == GoalStatus.STATUS_SUCCEEDED,
                                         FETCH_END_NAME.get(st.status, f'상태 {st.status}'))
            self._fetch_seen[gid] = st.status
        if active != self._fetch_active:
            self._fetch_active = active
            self.fetch_active.emit(active)

    # ---- 위치 다시 잡기 ----
    def set_initial_pose(self, x, y, yaw):
        m = PoseWithCovarianceStamped()
        m.header.frame_id = 'map'
        m.header.stamp = self._bridge.sim_stamp()   # 시뮬레이션 시각 (노드 시계는 벽시계)
        m.pose.pose.position.x, m.pose.pose.position.y = float(x), float(y)
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = _quat(yaw)
        m.pose.covariance[0] = m.pose.covariance[7] = 0.25
        m.pose.covariance[35] = 0.068
        self._init_pub.publish(m)
