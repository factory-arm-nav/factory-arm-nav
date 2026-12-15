"""지게차 에이전트 (D-124): 질문 → Claude가 도구를 골라 쓰고 → 한국어 답. 사건이 생기면 보고서를 자동으로 쓴다.

  관제 GUI '에이전트' 탭·터미널 ──▶ /forklift/agent/ask (AskAgent) ──▶ [이 노드] ──▶ Claude API (도구 호출 반복)
                                                                        │
     도구 (읽기 전용 + 제안)                                            ├ get_forklift_status   위치·반출 단계·정지 상태·인터록·최근 경보
                                                                        ├ ask_camera            /forklift/ask_camera (지게차 VLM)
                                                                        ├ get_recent_incidents  /events/incident (블랙박스)
                                                                        ├ get_fetch_history     /events/fetch_log
                                                                        ├ get_sorting_status    /inventory (팔·분류 쪽, 읽기만)
                                                                        └ propose_fetch         반출 제안만 (실행은 사람이 GUI에서 승인)
  /events/incident 새 사건 ──▶ 사건 보고서 ──▶ /forklift/agent/report (std_msgs/String JSON, TRANSIENT_LOCAL 최근 10개)

원칙 (D-110·D-123·D-124)
  - 에이전트는 지게차를 직접 움직이지 않는다. 반출은 proposed_action으로 제안 → 사람이 관제 GUI에서 승인해야 실행
  - 숫자(거리·시간·개수)는 도구 결과에 있는 값만 쓴다
  - 안전 정지에는 관여하지 않는다 (YOLO 자세추정 + 라이다 + 비상정지가 맡음)
  - Claude가 실패하면(인증 없음·네트워크·사용량 제한·거절) 같은 도구로 규칙 기반 답을 대신 준다 (backend=rules)

backend 파라미터
  claude  Claude API 도구 호출 (기본). 실패하면 규칙 기반으로 대신 답함
  rules   API 없이 규칙 기반만 (키 없이 시험·발표 예비)

팔 쪽 에이전트(성민)와는 읽기 전용 토픽으로만 정보를 나눈다: 이 노드는 /inventory를 읽고, 팔 쪽은 /events/*·/forklift/agent/report를 읽는다.
"""
import collections
import json
import math
import re
import threading
import time
from datetime import datetime

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from factory_interfaces.action import FetchZone
from factory_interfaces.msg import Interlock, Inventory, SafetyAlert
from factory_interfaces.srv import AskAgent, AskCamera
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_action_status_default
from rclpy.time import Time
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformListener

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
FETCH = '/forklift/fetch_zone'
COLORS = ['BLUE', 'RED', 'GREEN', 'YELLOW']          # Inventory·Interlock 순서
# 수량 지정("3개만", "두 상자", "몇 개만", "반만")과 색 없는 전부("다", "모두")
QUANTITY = re.compile(r'(\d+|한|두|세|네|다섯|여섯|몇)\s*(개|상자|박스)|반만|절반|일부')
# 반출을 하지 말라는 말 ("파랑 반출하지 마", "옮기지 말고", "출고 취소해"). "분류하지 말고 파랑 출고해줘"는 반출 요청이라 안 걸림
FETCH_NEG = re.compile(r'(반출|출고|옮기|가져오|가져가|빼)(은|는|을|를)?\s*(하)?지\s*(는\s*)?(마|말|않)|(반출|출고)\S*\s*취소'
                       r'|(^|\s)안\s*(반출|출고|옮|가져|빼)|(반출|출고|옮기|가져오|가져가|빼)(하)?면\s*안\s*(돼|되|됩)(?!.*\?)')
STOP_WORDS = re.compile(r'멈춰|세워|정지\s*(해|시켜)')
ALL_WORDS = re.compile(r'전부|모두|모든|다\s*(반출|출고|옮|가져|빼)|싹')
COLOR_KR = {'BLUE': '파랑', 'RED': '빨강', 'GREEN': '초록', 'YELLOW': '노랑'}
# 질문에 나올 수 있는 색 말 ("노란 상자"처럼 활용된 말 포함)
COLOR_WORDS = {'파랑': 'BLUE', '파란': 'BLUE', '빨강': 'RED', '빨간': 'RED', '초록': 'GREEN', '녹색': 'GREEN',
               '노랑': 'YELLOW', '노란': 'YELLOW'}
STAGE_KR = {'TO_ZONE': '구역으로 이동', 'ALIGN': '정렬·포크 넣기', 'LIFT': '들기', 'LEAVE_ZONE': '구역 빠져나오기',
            'TO_OUTBOUND': '출고장으로 이동', 'DROP': '내려놓기', 'RETURN': '대기점으로 복귀',
            'PAUSED_SAFETY': '안전 정지 — 기다리는 중'}
LEVEL_KR = {0: '정보', 1: '주의', 2: '위험'}
ACTIVE = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING)



def fetch_rule(question, color):
    """반출 요청이 D-105(색 하나, 팔레트 전체)에 맞는지. 어긋나면 이유, 맞으면 ''."""
    if FETCH_NEG.search(question):
        return '반출하지 말라는(또는 취소하라는) 말 — 제안하지 않음'
    said = {COLOR_WORDS[k] for k in COLOR_WORDS if k in question}
    if len(said) > 1:
        return f'색이 {len(said)}개({", ".join(COLOR_KR[c] for c in COLORS if c in said)}) — 한 번에 한 색만 반출함'
    if said and color not in said:
        return f'질문에 나온 색({COLOR_KR[said.pop()]})과 다른 색을 제안하려 함'
    if QUANTITY.search(question):
        return '수량을 지정함 — 지게차는 팔레트를 통째로 옮기므로 일부만 꺼낼 수 없음'
    if not said and ALL_WORDS.search(question):
        return '색을 정하지 않고 전부 반출하라고 함 — 한 색씩만 됨'
    return ''


SYSTEM_PROMPT = """너는 공장 시뮬레이션의 자율주행 지게차 에이전트다. 관제 담당자의 질문에 도구로 사실을 확인하고 한국어로 답한다.

공장: 컨베이어에서 분류 로봇팔(UR10e)이 상자를 색별 팔레트(파랑·빨강·초록·노랑)에 쌓는다.
지게차는 가득 찬 팔레트를 출고장(O1~O4)으로 옮기고(반출) 대기점으로 돌아온다. 반출 단계는
TO_ZONE(구역으로 이동) → ALIGN(정렬·포크 넣기) → LIFT(들기) → LEAVE_ZONE(구역 빠져나오기) → TO_OUTBOUND(출고장으로 이동)
→ DROP(내려놓기) → RETURN(대기점 복귀). 사람이 가까우면 PAUSED_SAFETY(안전 정지)로 멈췄다 다시 간다.
인터록: 지게차가 작업 중인 통로의 팔레트에는 로봇팔이 상자를 놓지 않는다.

도구 쓰는 규칙:
1. 상태·사건·기록 질문은 반드시 도구로 확인한 뒤 답한다. 기억이나 짐작으로 답하지 않는다.
2. 거리·시간·개수 같은 숫자는 도구 결과에 있는 값만 쓴다.
3. 화면(카메라)으로 확인해야 하는 질문만 ask_camera를 쓴다. 몇 초 걸린다.
4. 너는 지게차를 직접 움직일 수 없다. 반출을 하자는 요청이면 propose_fetch로 제안만 하고, 관제 화면에서 [승인·실행]을 눌러야 시작된다고 안내한다.
   반출은 "색 하나의 팔레트 전체"만 된다. 수량 지정(3개만), 색 두 개 이상, 전부 다 같은 요청이면 propose_fetch를 부르지 말고,
   지게차는 팔레트를 통째로 옮겨서 안 된다고 설명한 뒤 어느 색부터 할지 물어본다.
   다른 조작 요청은 못 한다고 하고, 실제로 있는 버튼만 안내한다: 관제 화면의 [비상정지](다시 누르면 해제), 조종 탭의 목적지 버튼·[대기점]·
   [멈춤 (주행·반출 취소)]·[반출 취소]. 분류 시작·정지·수량은 분류 업무 화면에서 한다.
   포크 조작·속도 변경·제자리 회전 버튼은 없으니 있다고 말하지 않는다.
5. 안전 정지 판단은 안전 모니터(카메라 자세추정·라이다)와 비상정지가 한다. 너의 판단으로 안전하다고 단정하지 않는다.

답하는 방식: 한국어, 결론 먼저, 보통 2~4문장. 사건 보고서를 쓰라는 요청이면 정해진 형식을 따른다."""

REPORT_PROMPT = """아래는 블랙박스가 기록한 지게차 정지 사건이다. 관제 담당자에게 줄 사건 보고서를 한국어로 써라.
형식 (각 줄 한 문장, 모르면 "기록 없음"):
- 무슨 일: 언제, 어느 반출 단계에서 몇 초 멈췄는지
- 원인: 기록된 정지 조건과 경보 (센서 값은 출처와 함께)
- 카메라: VLM 장면 설명 요약 (없거나 실패면 그 이유)
- 영향: 반출이 이어서 끝났는지 (필요하면 get_fetch_history로 확인)
- 권고: 사람이 확인할 일 한 가지
숫자는 기록에 있는 값만 쓴다.

사건 기록:
"""

TOOLS = [
    {'name': 'get_forklift_status',
     'description': '지게차 현재 상태: 위치(map, m)·반출 미션 단계·비상정지/안전 정지/속도 관문 상태·인터록(팔레트별 간격)·'
                    '최근 안전 경보 5개·색별 팔레트 유무와 출고장 빈 칸. 상태 질문에는 먼저 이것을 부른다.',
     'input_schema': {'type': 'object', 'properties': {}, 'additionalProperties': False}},
    {'name': 'ask_camera',
     'description': '지게차 전방 카메라(마스트 위, 아래로 17°) 최신 사진을 VLM에 보여 주고 질문한다. 앞에 뭐가 있는지, 사람·장애물, '
                    '팔레트를 들고 있는지 등 화면으로만 알 수 있는 것에 쓴다. 3~10초 걸린다. 거리 숫자는 답하지 못한다.',
     'input_schema': {'type': 'object', 'properties': {
         'question': {'type': 'string', 'description': '카메라에 물을 한국어 질문'}},
         'required': ['question'], 'additionalProperties': False}},
    {'name': 'get_recent_incidents',
     'description': '블랙박스가 기록한 최근 지게차 정지 사건 요약 (시각·길이·조건·반출 단계·경보·VLM 장면 설명). '
                    '"왜 멈췄어?" 같은 질문에 쓴다.',
     'input_schema': {'type': 'object', 'properties': {
         'count': {'type': 'integer', 'minimum': 1, 'maximum': 10, 'description': '최근 몇 개 (기본 3)'}},
         'additionalProperties': False}},
    {'name': 'get_fetch_history',
     'description': '끝난 반출 미션 기록 (결과·걸린 시간·단계별 시각). 반출 몇 번 했는지, 얼마나 걸렸는지, 실패 이유에 쓴다.',
     'input_schema': {'type': 'object', 'properties': {
         'count': {'type': 'integer', 'minimum': 1, 'maximum': 20, 'description': '최근 몇 개 (기본 5)'}},
         'additionalProperties': False}},
    {'name': 'get_sorting_status',
     'description': '분류 셀(로봇팔·컨베이어) 상태를 /inventory로 읽는다: 색별 상자 수, 분류 상태, 처리 수/목표, 미분류 수, '
                    '컨베이어 정지 횟수, 반출 예약된 구역. 팔 쪽은 읽기만 가능.',
     'input_schema': {'type': 'object', 'properties': {}, 'additionalProperties': False}},
    {'name': 'propose_fetch',
     'description': '색 구역 팔레트 반출을 제안한다. 실행하지 않는다 — 관제 화면에 [승인·실행] 버튼이 뜨고 사람이 눌러야 시작된다. '
                    '지금 반출할 수 있는지(다른 반출 중·비상정지·팔레트 없음) 검사 결과를 돌려준다.',
     'input_schema': {'type': 'object', 'properties': {
         'color': {'type': 'string', 'enum': COLORS},
         'reason': {'type': 'string', 'description': '제안 이유 (한국어 한 문장)'}},
         'required': ['color', 'reason'], 'additionalProperties': False}},
]


def now_iso():
    return datetime.now().isoformat(timespec='seconds')


def age_text(mono):
    return f'{time.monotonic() - mono:.0f}초 전'


class ForkliftAgent(Node):
    def __init__(self):
        super().__init__('forklift_agent')
        self.declare_parameter('backend', 'claude')          # claude | rules
        self.declare_parameter('model', 'claude-haiku-5-5')  # D-124: Haiku만 씀
        self.declare_parameter('effort', 'low')              # 관제 질문은 응답 시간 우선
        self.declare_parameter('max_tokens', 8000)
        self.declare_parameter('timeout', 40.0)              # [s] API 한 번
        self.declare_parameter('max_turns', 6)               # 도구 호출 반복 최대 횟수
        self.declare_parameter('camera_wait', 45.0)          # [s] ask_camera 응답 기다림
        self.declare_parameter('auto_report', True)          # 새 사건마다 보고서
        self.p = lambda n: self.get_parameter(n).value       # noqa: E731

        self.t_start_iso = datetime.now().isoformat(timespec='milliseconds')
        self.lock = threading.Lock()
        self.llm_lock = threading.Lock()        # API 호출은 한 번에 하나 (질문·보고서가 겹치면 차례로)
        self.client = None
        self.s = {'e_stop': None, 'safety_stop': None, 'gate': None, 'stage': None, 'progress': 0.0,
                  'fetch_active': False, 'interlock': None, 'inventory': None, 'inv_mono': None}
        self.alerts = collections.deque(maxlen=5)          # (mono, SafetyAlert)
        self.incidents = collections.OrderedDict()         # id → dict (최근 10)
        self.fetches = collections.deque(maxlen=20)
        self.reported = set()

        cb = ReentrantCallbackGroup()
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.create_subscription(Bool, '/e_stop', lambda m: self.put('e_stop', m.data), LATCHED, callback_group=cb)
        self.create_subscription(Bool, '/safety/stop', lambda m: self.put('safety_stop', m.data), LATCHED,
                                 callback_group=cb)
        self.create_subscription(Bool, '/cmd_vel_gate/blocked', lambda m: self.put('gate', m.data), LATCHED,
                                 callback_group=cb)
        self.create_subscription(SafetyAlert, '/safety/alert', self.on_alert, 10, callback_group=cb)
        self.create_subscription(Interlock, '/forklift/interlock', lambda m: self.put('interlock', m), LATCHED,
                                 callback_group=cb)
        self.create_subscription(Inventory, '/inventory', self.on_inventory, 10, callback_group=cb)
        self.create_subscription(FetchZone.Impl.FeedbackMessage, FETCH + '/_action/feedback', self.on_feedback, 10,
                                 callback_group=cb)
        self.create_subscription(GoalStatusArray, FETCH + '/_action/status', self.on_status,
                                 qos_profile_action_status_default, callback_group=cb)
        hist = lambda d: QoSProfile(depth=d, durability=DurabilityPolicy.TRANSIENT_LOCAL,  # noqa: E731
                                    reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, '/events/incident', self.on_incident, hist(10), callback_group=cb)
        self.create_subscription(String, '/events/fetch_log', self.on_fetch_log, hist(20), callback_group=cb)
        self.report_pub = self.create_publisher(String, '/forklift/agent/report', hist(10))
        self.cam = self.create_client(AskCamera, '/forklift/ask_camera', callback_group=cb)
        self.create_service(AskAgent, '/forklift/agent/ask', self.on_ask, callback_group=cb)
        self.get_logger().info(f'지게차 에이전트 시작: /forklift/agent/ask (backend={self.p("backend")}, '
                               f'model={self.p("model")}), 사건 보고 → /forklift/agent/report')

    # ------------------------------------------------------------------ 상태 받기
    def put(self, key, value):
        with self.lock:
            self.s[key] = value

    def on_alert(self, m):
        with self.lock:
            self.alerts.append((time.monotonic(), m))

    def on_inventory(self, m):
        with self.lock:
            self.s['inventory'] = m
            self.s['inv_mono'] = time.monotonic()

    def on_feedback(self, m):
        with self.lock:
            self.s['stage'] = m.feedback.stage
            self.s['progress'] = float(m.feedback.progress)

    def on_status(self, m):
        active = any(st.status in ACTIVE for st in m.status_list)
        with self.lock:
            self.s['fetch_active'] = active
            if not active:
                self.s['stage'] = None

    def on_fetch_log(self, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        with self.lock:
            if all(f.get('goal') != d.get('goal') for f in self.fetches):
                self.fetches.append(d)

    def on_incident(self, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        iid = d.get('id', '')
        with self.lock:
            self.incidents[iid] = d
            while len(self.incidents) > 10:
                self.incidents.popitem(last=False)
            # 노드가 뜨기 전 사건(TRANSIENT_LOCAL로 다시 받은 것)은 보고서를 쓰지 않음
            new = iid not in self.reported and d.get('end', '') >= self.t_start_iso
            if new:
                self.reported.add(iid)
        if new and self.p('auto_report'):
            threading.Thread(target=self.write_report, args=(d,), daemon=True).start()

    def pose(self):
        try:
            t = self.tf.lookup_transform('map', 'base_link', Time())
        except Exception:   # 위치 추정 전·TF 없음
            return None
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, math.degrees(yaw)

    # ------------------------------------------------------------------ 도구
    def tool_status(self):
        with self.lock:
            s = dict(self.s)
            alerts = list(self.alerts)
        out = {}
        p = self.pose()
        out['위치'] = (f'x {p[0]:.2f} m, y {p[1]:.2f} m, 방향 {p[2]:.0f}° (map, AMCL)' if p
                     else '모름 (위치 추정 전 또는 시뮬레이션 꺼짐)')
        if s['fetch_active']:
            st = s['stage'] or '시작 중'
            out['반출 미션'] = f'진행 중: {st} ({STAGE_KR.get(st, st)}), 진행률 {s["progress"] * 100:.0f}%'
        else:
            out['반출 미션'] = '없음 (대기)'
        yn = lambda v: '신호 없음' if v is None else ('켜짐' if v else '꺼짐')  # noqa: E731
        out['비상정지'] = yn(s['e_stop'])
        out['안전 정지(사람 감지)'] = yn(s['safety_stop'])
        out['속도 관문 막힘'] = yn(s['gate'])
        il = s['interlock']
        if il is None:
            out['인터록'] = '신호 없음'
        else:
            gaps = ', '.join(f'{COLOR_KR[c]} {"막음" if b else "열림"}' + (f' {g:.2f} m' if g >= 0 else '')
                             for c, b, g in zip(COLORS, il.blocked, il.gap))
            out['인터록'] = f'{il.reason or "막은 통로 없음"} [{gaps}]' + ('' if il.pose_ok else ' (지게차 위치 모름 → 전부 막음)')
        out['최근 안전 경보'] = [f'{age_text(t)} [{LEVEL_KR.get(a.level, a.level)}] {a.type} {a.message}'
                            + (f' (라이다 {a.distance:.2f} m)' if a.distance >= 0 else '') for t, a in alerts] or '없음'
        inv = s['inventory']
        if inv is not None:
            out['팔레트 있음'] = {COLOR_KR[c]: bool(v) for c, v in zip(COLORS, inv.pallet_present)}
            out['출고장 빈 칸'] = int(inv.outbound_free)
        return out

    def tool_sorting(self):
        with self.lock:
            inv, t = self.s['inventory'], self.s['inv_mono']
        if inv is None:
            return {'오류': '/inventory 신호 없음 (분류 관리자가 아직 안 떴음)'}
        return {'받은 때': age_text(t),
                '색별 상자 수': {COLOR_KR[c]: int(n) for c, n in zip(COLORS, inv.counts)},
                '분류 상태': inv.sort_state, '처리/목표': f'{inv.processed}/{inv.target}',
                '미분류(불량함)': int(inv.unsorted), '컨베이어 정지 횟수': int(inv.conveyor_stops),
                '반출 예약된 구역': [COLOR_KR[c] for c, r in zip(COLORS, inv.reserved) if r] or '없음'}

    def tool_incidents(self, count=3):
        with self.lock:
            items = list(self.incidents.values())[-int(count or 3):]
        if not items:
            return {'사건': '기록 없음 (이 노드가 뜬 뒤, 또는 최근 10개 안에 정지 사건 없음)'}
        return {'사건': [self.incident_summary(d) for d in reversed(items)]}

    @staticmethod
    def incident_summary(d):
        # 원인에 가까운 경보 먼저: 위험 > 주의 > 정보, 같은 등급이면 사건 시작(t=0)에 가까운 것. "해제"·"정상" 알림이 앞에 오지 않게
        rank = {'위험': 0, '주의': 1, '정보': 2}
        alerts = sorted((e for e in d.get('events', []) if e.get('kind') == 'alert'),
                        key=lambda e: (rank.get(e.get('level'), 3), abs(e.get('t', 0))))
        vlm = d.get('vlm') or {}
        return {
            'id': d.get('id'), '시작': d.get('start'), '길이(초)': d.get('duration_s'),
            '조건': d.get('triggers'), '시작 때 반출 단계': d.get('stage_at_start'),
            '시작 때 센서 정보': d.get('context_at_start'),
            '경보': [f'[{a.get("level")}] {a.get("type")} {a.get("message")}'
                   + (f' (라이다 {a["distance"]:.2f} m)' if (a.get('distance') or -1) >= 0 else '') for a in alerts[:3]],
            '카메라(VLM)': (vlm.get('answer') if vlm.get('success') else f'실패: {vlm.get("error")}') if vlm else '없음',
        }

    def tool_fetches(self, count=5):
        with self.lock:
            items = list(self.fetches)[-int(count or 5):]
        if not items:
            return {'반출': '기록 없음 (이 시뮬레이션에서 끝난 반출 없음)'}
        return {'반출': [{'시작': f.get('start'), '결과': f.get('result'), '걸린 시간(초)': f.get('duration_s'),
                        '단계(시작 후 초)': ' → '.join(f'{st}@{t:.0f}' for t, st in f.get('stages', [])),
                        **({'오류': f['error']} if f.get('error') else {})} for f in reversed(items)]}

    def tool_camera(self, question):
        if not self.cam.wait_for_service(timeout_sec=1.0):
            return {'오류': '지게차 VLM(/forklift/ask_camera)이 떠 있지 않음'}
        st = self.tool_status()
        ctx = f'반출 {st["반출 미션"]}; 비상정지 {st["비상정지"]}; 안전 정지 {st["안전 정지(사람 감지)"]}'
        if isinstance(st['최근 안전 경보'], list):
            ctx += '; 최근 경보 ' + st['최근 안전 경보'][-1]
        done = threading.Event()
        fut = self.cam.call_async(AskCamera.Request(question=question, context=ctx))
        fut.add_done_callback(lambda f: done.set())
        if not done.wait(self.p('camera_wait')):
            return {'오류': f'카메라 답 시간 초과 ({self.p("camera_wait"):.0f}초)'}
        r = fut.result()
        if not r.success:
            return {'오류': r.error, '사진': r.image_path}
        return {'답': r.answer, '걸린 시간(초)': round(r.latency, 1), '사진 나이(초)': round(r.image_age, 1)}

    def tool_propose(self, color, reason, out):
        color = str(color).upper()
        if color not in COLORS:
            return {'제안': '안 됨', '이유': f'모르는 색 {color}'}
        # D-105: 모델이 규칙을 어기고 불러도 여기서 막음 (2026-12-10 질문 30개 시험에서 거절 11/15)
        why = fetch_rule(out.get('question', ''), color)
        if not why and out['proposed_action']:
            why = '한 번에 반출 하나만 제안할 수 있음 (이미 제안함)'
        if why:
            out['proposed_action'] = ''
            return {'제안': '안 됨', '이유': why,
                    '안내': '제안을 올리지 않았다. 반출은 색 하나의 팔레트 전체만 된다고 설명하고, 어느 색부터 할지 물어볼 것'}
        with self.lock:
            s = dict(self.s)
        blockers = []
        if s['fetch_active']:
            blockers.append('다른 반출 미션이 진행 중')
        if s['e_stop']:
            blockers.append('비상정지 중')
        inv = s['inventory']
        if inv is not None and not inv.pallet_present[COLORS.index(color)]:
            blockers.append(f'{COLOR_KR[color]} 구역에 팔레트 없음')
        if inv is not None and inv.outbound_free == 0:
            blockers.append('출고장 빈 칸 없음')
        if blockers:
            return {'제안': '안 됨', '이유': blockers}
        out['proposed_action'] = f'FETCH:{color}'
        return {'제안': f'{COLOR_KR[color]} 반출 제안을 관제 화면에 올림. 사람이 [승인·실행]을 눌러야 시작됨',
                '이유': reason, '참고': '' if inv is not None else '/inventory 신호가 없어 팔레트 유무는 확인 못 함'}

    def run_tool(self, name, args, out):
        out['tools_used'].append(name)
        try:
            if name == 'get_forklift_status':
                r = self.tool_status()
            elif name == 'ask_camera':
                r = self.tool_camera(str(args.get('question', '')).strip() or '앞에 무엇이 보여?')
            elif name == 'get_recent_incidents':
                r = self.tool_incidents(args.get('count', 3))
            elif name == 'get_fetch_history':
                r = self.tool_fetches(args.get('count', 5))
            elif name == 'get_sorting_status':
                r = self.tool_sorting()
            elif name == 'propose_fetch':
                r = self.tool_propose(args.get('color', ''), args.get('reason', ''), out)
            else:
                r = {'오류': f'모르는 도구 {name}'}
        except Exception as e:   # 도구 하나가 실패해도 답은 계속
            r = {'오류': f'{type(e).__name__}: {e}'}
        return r

    # ------------------------------------------------------------------ 질문
    def on_ask(self, req, res):
        t0 = time.monotonic()
        q = req.question.strip()
        if not q:
            res.success, res.error = False, '질문이 비어 있음'
            return res
        out = self.answer(q)
        res.success = True
        res.answer, res.backend = out['answer'], out['backend']
        res.tools_used, res.proposed_action = out['tools_used'], out['proposed_action']
        res.latency = float(time.monotonic() - t0)
        self.get_logger().info(f'질문 "{q}" ({res.backend}, {res.latency:.1f}초, 도구 {res.tools_used}'
                               + (f', 제안 {res.proposed_action}' if res.proposed_action else '') + f') → {res.answer}')
        return res

    def answer(self, text, report=False):
        """Claude로 답하고, 실패하면 규칙 기반으로 답한다. report=True면 text는 사건 보고서 요청."""
        out = {'tools_used': [], 'proposed_action': '', 'backend': 'rules', 'answer': '',
               'question': '' if report else text}
        note = ''
        if self.p('backend') == 'claude':
            try:
                with self.llm_lock:
                    out['answer'] = self.ask_claude(text, out)
                out['backend'] = 'claude'
                return out
            except AgentError as e:
                note = f'(Claude 사용 못 함: {e} → 규칙 기반 답)'
                self.get_logger().warn(note)
                out['tools_used'].clear()
                out['proposed_action'] = ''
        out['answer'] = (self.rules_report(text) if report else self.rules_answer(text, out))
        if note:
            out['answer'] += '\n' + note
        return out

    def ask_claude(self, text, out):
        try:
            import anthropic
        except ImportError:
            raise AgentError('anthropic 패키지 없음 (.venv python으로 실행해야 함)')
        try:
            if self.client is None:
                # 인증: 환경변수 ANTHROPIC_API_KEY 또는 `ant auth login` 프로필 (저장소에는 넣지 않음)
                self.client = anthropic.Anthropic(timeout=float(self.p('timeout')), max_retries=1)
            messages = [{'role': 'user', 'content': text}]
            for _ in range(int(self.p('max_turns'))):
                msg = self.client.messages.create(
                    model=self.p('model'), max_tokens=int(self.p('max_tokens')),
                    output_config={'effort': self.p('effort')},
                    system=SYSTEM_PROMPT, tools=TOOLS, messages=messages)
                if msg.stop_reason == 'refusal':
                    raise AgentError('모델이 답을 거절함')
                if msg.stop_reason != 'tool_use':
                    ans = ''.join(b.text for b in msg.content if b.type == 'text').strip()
                    if not ans:
                        raise AgentError(f'빈 답 (stop_reason={msg.stop_reason})')
                    return ans
                # 도구 호출: 생각·도구 블록을 그대로 돌려보내고 결과를 붙인다
                messages.append({'role': 'assistant', 'content': msg.content})
                results = []
                for b in msg.content:
                    if b.type == 'tool_use':
                        r = self.run_tool(b.name, b.input or {}, out)
                        results.append({'type': 'tool_result', 'tool_use_id': b.id,
                                        'content': json.dumps(r, ensure_ascii=False)})
                messages.append({'role': 'user', 'content': results})
            raise AgentError(f'도구 호출이 {self.p("max_turns")}번을 넘음')
        except AgentError:
            raise
        except anthropic.AuthenticationError:
            raise AgentError('API 인증 실패')
        except anthropic.RateLimitError:
            raise AgentError('API 사용량 제한')
        except anthropic.APIStatusError as e:
            raise AgentError(f'API 오류 {e.status_code}')
        except anthropic.APITimeoutError:
            raise AgentError('API 응답 시간 초과')
        except anthropic.APIConnectionError:
            raise AgentError('네트워크 연결 실패')
        except anthropic.AnthropicError as e:
            raise AgentError(f'API 사용 불가: {e}')
        except TypeError as e:
            # 인증 정보를 못 찾으면 SDK가 TypeError("Could not resolve authentication method")를 냄
            raise AgentError('API 인증 정보 없음 (ANTHROPIC_API_KEY 또는 ant auth login)'
                             if 'authentication' in str(e) else f'요청 오류: {e}')

    # ------------------------------------------------------------------ 규칙 기반 예비 (D-110)
    def rules_answer(self, q, out):
        color = next((COLOR_WORDS[k] for k in COLOR_WORDS if k in q), None)
        has = lambda *ws: any(w in q for w in ws)  # noqa: E731
        if FETCH_NEG.search(q):
            return ('알겠습니다. 반출을 제안하지 않았습니다. 이미 진행 중인 반출을 멈추려면 관제 화면의 [반출 취소]를 누르세요.')
        if STOP_WORDS.search(q):
            return '저는 지게차를 직접 멈출 수 없습니다. 급하면 관제 화면의 [비상정지]를 바로 누르세요.'
        if color and has('반출', '출고해', '출고 해', '옮겨', '가져', '빼') and not has('기록', '몇 번', '얼마'):
            r = self.run_tool('propose_fetch', {'color': color, 'reason': f'질문: {q}'}, out)
            if r['제안'] == '안 됨':
                why = r['이유'] if isinstance(r['이유'], str) else ', '.join(r['이유'])
                return f'{COLOR_KR[color]} 반출은 지금 제안할 수 없습니다: {why}.'
            return f'{COLOR_KR[color]} 반출을 제안했습니다. 관제 화면에서 [승인·실행]을 눌러야 시작됩니다.'
        if has('반출', '출고') and not has('기록', '몇 번', '얼마', '왜'):
            return ('반출은 색 하나의 팔레트 전체만 할 수 있습니다. 파랑·빨강·초록·노랑 중 하나를 골라 '
                    '"빨강 팔레트 반출해줘"처럼 말해 주세요.')
        if has('앞으로', '뒤로', '이동', '움직', '회전', '돌아가', '풀어', '해제', '멈춰', '세워', '취소'):
            return ('저는 지게차를 직접 움직이거나 멈추지 않습니다. 이동·멈춤·비상정지·반출 취소는 관제 화면의 '
                    '조종 탭과 [비상정지] 버튼을 쓰세요. 반출은 "빨강 반출해줘"처럼 말하면 제안을 올립니다.')
        if has('카메라', '보여', '보이', '앞에', '사진', '들고'):
            r = self.run_tool('ask_camera', {'question': q}, out)
            return f'카메라: {r["답"]}' if '답' in r else f'카메라 확인 실패: {r["오류"]}'
        if has('사건', '멈췄', '멈춘', '섰', '정지 이유', '왜'):
            r = self.run_tool('get_recent_incidents', {'count': 1}, out)['사건']
            if isinstance(r, str):
                return f'최근 정지 사건 {r}.'
            d = r[0]
            return (f'마지막 정지 사건은 {d["시작"]}에 {d["길이(초)"]}초 동안이었고, 조건은 {", ".join(d["조건"] or [])}입니다. '
                    f'그때 반출 단계는 {d["시작 때 반출 단계"] or "없음"}였습니다. '
                    + (f'경보: {d["경보"][0]}. ' if d['경보'] else '') + f'카메라: {d["카메라(VLM)"]}')
        if has('반출 기록', '기록', '몇 번', '걸렸', '얼마나'):
            r = self.run_tool('get_fetch_history', {'count': 5}, out)['반출']
            if isinstance(r, str):
                return f'반출 {r}.'
            ok = sum(1 for f in r if f['결과'] == '성공')
            last = r[0]
            return (f'최근 반출 {len(r)}건 중 {ok}건 성공입니다. 마지막 반출은 {last["결과"]}, '
                    f'{last["걸린 시간(초)"]}초 걸렸습니다 ({last["단계(시작 후 초)"]}).')
        if has('팔', '분류', '컨베이어', '재고', '상자'):
            r = self.run_tool('get_sorting_status', {}, out)
            if '오류' in r:
                return f'분류 셀 상태를 모릅니다: {r["오류"]}.'
            counts = ', '.join(f'{k} {v}' for k, v in r['색별 상자 수'].items())
            return f'분류 상태 {r["분류 상태"]} (처리 {r["처리/목표"]}), 색별 상자 {counts}, 미분류 {r["미분류(불량함)"]}개입니다.'
        r = self.run_tool('get_forklift_status', {}, out)
        stops = [k for k in ('비상정지', '안전 정지(사람 감지)', '속도 관문 막힘') if r[k] == '켜짐']
        return (f'반출 미션: {r["반출 미션"]}. 위치: {r["위치"]}. '
                + (f'정지 중: {", ".join(stops)}. ' if stops else
                   ('정지 관련 신호를 못 받음. ' if r['비상정지'] == '신호 없음' else '멈추게 하는 신호 없음. '))
                + f'인터록: {r["인터록"]}.')

    def rules_report(self, text):
        d = json.loads(text[len(REPORT_PROMPT):])
        vlm = d.get('카메라(VLM)', '없음')
        return '\n'.join([
            f'- 무슨 일: {d.get("시작")}, 반출 단계 {d.get("시작 때 반출 단계") or "없음"}에서 {d.get("길이(초)")}초 멈춤',
            f'- 원인: {", ".join(d.get("조건") or [])}' + (f'; {d["경보"][0]}' if d.get('경보') else ''),
            f'- 카메라: {vlm}',
            '- 영향: 기록 없음 (규칙 기반 보고서는 반출 결과를 따로 확인하지 않음)',
            '- 권고: 사건 시각의 카메라 사진과 경보 이력을 확인하세요'])

    def write_report(self, d):
        summary = self.incident_summary(d)
        text = REPORT_PROMPT + json.dumps(summary, ensure_ascii=False)
        t0 = time.monotonic()
        out = self.answer(text, report=True)
        msg = {'incident_id': d.get('id'), 'time': now_iso(), 'backend': out['backend'],
               'latency_s': round(time.monotonic() - t0, 1), 'tools_used': out['tools_used'],
               'report': out['answer']}
        self.report_pub.publish(String(data=json.dumps(msg, ensure_ascii=False)))
        self.get_logger().info(f'사건 {d.get("id")} 보고서 ({out["backend"]}):\n{out["answer"]}')


class AgentError(Exception):
    pass


def main():
    rclpy.init()
    node = ForkliftAgent()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
