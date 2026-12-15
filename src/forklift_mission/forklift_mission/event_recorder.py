"""블랙박스 사건 기록 (제안서 docs/proposals/agent_role.md 8.1 ①, 9.2): 지게차가 멈춘 사건을 앞뒤 기록과 함께 묶어 낸다.

  반출 단계·상태, /safety/alert, /forklift/interlock, /cmd_vel_gate/blocked, /e_stop, /safety/stop, /inventory,
  Gazebo 실제 위치(2 Hz) ──▶ [최근 120초 기록] ──▶ 사건이 끝나면
      /events/incident   (std_msgs/String, JSON, TRANSIENT_LOCAL 최근 10개)  → 에이전트가 사건 보고를 씀
      ~/.ros/factory_amr_nav/events/<사건 id>.json                          (저장소 밖)
  반출이 끝날 때마다
      /events/fetch_log  (std_msgs/String, JSON, TRANSIENT_LOCAL 최근 20개)  → 인수인계 보고(④)
      ~/.ros/factory_amr_nav/events/fetches.jsonl

사건이 되는 조건 (하나라도)
  - 관문 막힘 /cmd_vel_gate/blocked (비상정지·안전 정지·안전 모니터 신호 끊김 중 하나)
  - 비상정지 /e_stop, 안전 정지 /safety/stop
  - 반출 단계 PAUSED_SAFETY
  - 반출 실패(ABORTED)·취소(CANCELED) → 그 순간 한 번
  분류 sort_state PAUSED는 반출할 때마다 정상으로 생기므로 사건 조건에서 빼고 기록에만 남김
  시작 직후 startup_grace(15초)는 안전 모니터가 첫 신호를 보내기 전이라 사건으로 보지 않음

사건 하나 = 시작 앞 pre_sec(60초) + 조건이 풀리고 end_hold(2초) 지날 때까지 (최대 max_incident 120초)
사건이 시작되는 순간 /forklift/ask_camera(VLM)에 장면 설명을 물어 결과를 붙인다 (vlm_on_incident).
VLM 답을 기다리느라 사건 내보내기가 늦어질 수 있음 (최대 vlm_wait 40초).

sim time은 쓰지 않음 (time.monotonic + 벽시계 시각). Gazebo 위치는 인터록과 같은 방식(gz.transport).
"""
import collections
import json
import math
import os
import threading
import time
from datetime import datetime

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from factory_interfaces.action import FetchZone
from factory_interfaces.msg import Interlock, Inventory, SafetyAlert
from factory_interfaces.srv import AskCamera
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from gz.transport13 import SubscribeOptions
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_action_status_default
from std_msgs.msg import Bool, String

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
FETCH = '/forklift/fetch_zone'
DEFAULT_SAVE_DIR = os.path.expanduser('~/.ros/factory_amr_nav/events')
STATUS_KR = {GoalStatus.STATUS_SUCCEEDED: '성공', GoalStatus.STATUS_CANCELED: '취소',
             GoalStatus.STATUS_ABORTED: '실패'}
LEVEL_KR = {0: '정보', 1: '주의', 2: '위험'}
TRIGGER_KR = {'gate': '관문 막힘', 'e_stop': '비상정지', 'safety_stop': '안전 정지',
              'paused_safety': '반출 일시 정지', 'fetch_aborted': '반출 실패', 'fetch_canceled': '반출 취소'}


def now_iso():
    return datetime.now().isoformat(timespec='milliseconds')


class EventRecorder(Node):
    def __init__(self):
        super().__init__('forklift_event_recorder')
        self.declare_parameter('world_name', 'factory')
        self.declare_parameter('robot_name', 'forklift')
        self.declare_parameter('buffer_sec', 120.0)
        self.declare_parameter('pre_sec', 60.0)
        self.declare_parameter('end_hold', 2.0)
        self.declare_parameter('max_incident', 120.0)
        self.declare_parameter('startup_grace', 15.0)
        self.declare_parameter('vlm_on_incident', True)
        self.declare_parameter('vlm_wait', 40.0)
        self.declare_parameter('save_dir', DEFAULT_SAVE_DIR)
        self.p = lambda n: self.get_parameter(n).value       # noqa: E731
        os.makedirs(self.p('save_dir'), exist_ok=True)

        self.t_start = time.monotonic()
        self.lock = threading.Lock()
        self.events = collections.deque()     # (mono, iso, kind, dict)
        self.poses = collections.deque()      # (mono, x, y, yaw)
        self.robot = None                     # gz 스레드가 갱신
        self.flags = {'gate': False, 'e_stop': False, 'safety_stop': False, 'paused_safety': False}
        self.on_duty = True                   # 안전 모니터가 알려 줌 (없으면 늘 기록)
        self.safety_t = 0.0                   # 사람 때문에 멈춤이 마지막으로 켜져 있던 시각
        self.oneshot = []                     # 반출 실패·취소 (한 번짜리 조건)
        self.stage = None
        self.interlock_key = None
        self.sort_state = None
        self.last_alert = None                # (mono, SafetyAlert)
        self.goals = {}                       # goal id → {'status', 'start_mono', 'start_iso', 'stages'}
        self.incident = None
        self.closing = []                     # VLM 답을 기다리는 끝난 사건들

        self.inc_pub = self.create_publisher(String, '/events/incident', QoSProfile(
            depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.fetch_pub = self.create_publisher(String, '/events/fetch_log', QoSProfile(
            depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.vlm = self.create_client(AskCamera, '/forklift/ask_camera')

        self.create_subscription(Bool, '/cmd_vel_gate/blocked', lambda m: self.set_flag('gate', m.data), LATCHED)
        self.create_subscription(Bool, '/e_stop', lambda m: self.set_flag('e_stop', m.data), LATCHED)
        self.create_subscription(Bool, '/safety/stop', lambda m: self.set_flag('safety_stop', m.data), LATCHED)
        self.create_subscription(Bool, '/safety/on_duty', lambda m: setattr(self, 'on_duty', m.data), LATCHED)
        self.create_subscription(SafetyAlert, '/safety/alert', self.on_alert, 10)
        self.create_subscription(Interlock, '/forklift/interlock', self.on_interlock, LATCHED)
        self.create_subscription(Inventory, '/inventory', self.on_inventory, 10)
        self.create_subscription(FetchZone.Impl.FeedbackMessage, FETCH + '/_action/feedback', self.on_feedback, 10)
        self.create_subscription(GoalStatusArray, FETCH + '/_action/status', self.on_status,
                                 qos_profile_action_status_default)

        self.gz = GzNode()
        opts = SubscribeOptions()
        opts.msgs_per_sec = 2
        if not self.gz.subscribe(Pose_V, f"/world/{self.p('world_name')}/dynamic_pose/info", self.on_poses, opts):
            self.get_logger().error('Gazebo 위치 토픽 구독 실패')
        self.create_timer(0.5, self.step)
        self.get_logger().info(f'사건 기록 시작: 최근 {self.p("buffer_sec"):.0f}초 보관 → /events/incident, '
                               f'저장 {self.p("save_dir")}')

    # ------------------------------------------------------------------ 기록
    def add(self, kind, **data):
        self.events.append((time.monotonic(), now_iso(), kind, data))

    def set_flag(self, name, value):
        if self.flags[name] != bool(value):
            self.flags[name] = bool(value)
            self.add(name, on=bool(value))

    def on_alert(self, m):
        self.last_alert = (time.monotonic(), m)
        self.add('alert', level=LEVEL_KR.get(m.level, str(m.level)), type=m.type,
                 distance=round(float(m.distance), 2), message=m.message)

    def on_interlock(self, m):
        key = (tuple(m.blocked), m.pose_ok)
        if key != self.interlock_key:
            self.interlock_key = key
            colors = [c for c, b in zip(['BLUE', 'RED', 'GREEN', 'YELLOW'], m.blocked) if b]
            self.add('interlock', blocked=colors, reason=m.reason)

    def on_inventory(self, m):
        if m.sort_state != self.sort_state:
            self.sort_state = m.sort_state
            self.add('sort_state', state=m.sort_state, processed=int(m.processed), target=int(m.target))

    def on_feedback(self, m):
        st = m.feedback.stage
        if st != self.stage:
            self.stage = st
            self.add('stage', stage=st)
            g = self.goals.get(bytes(m.goal_id.uuid))
            if g is not None:
                g['stages'].append([round(time.monotonic() - g['start_mono'], 1), st])
        self.set_flag('paused_safety', st == 'PAUSED_SAFETY')

    def on_status(self, m):
        for s in m.status_list:
            gid = bytes(s.goal_info.goal_id.uuid)
            g = self.goals.get(gid)
            if g is None:
                if s.status in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING):
                    self.goals[gid] = {'status': s.status, 'start_mono': time.monotonic(), 'start_iso': now_iso(),
                                       'stages': []}
                    self.add('fetch_start', goal=gid.hex()[:8])
                continue
            if s.status == g['status']:
                continue
            g['status'] = s.status
            if s.status in STATUS_KR:
                self.finish_fetch(gid, g, s.status)

    def finish_fetch(self, gid, g, status):
        dur = time.monotonic() - g['start_mono']
        self.add('fetch_end', goal=gid.hex()[:8], result=STATUS_KR[status], duration_s=round(dur, 1))
        if status == GoalStatus.STATUS_ABORTED:
            self.oneshot.append('fetch_aborted')
        elif status == GoalStatus.STATUS_CANCELED:
            self.oneshot.append('fetch_canceled')
        rec = {'goal': gid.hex()[:8], 'start': g['start_iso'], 'end': now_iso(), 'result': STATUS_KR[status],
               'duration_s': round(dur, 1), 'stages': g['stages']}
        self.publish_json(self.fetch_pub, rec)
        with open(os.path.join(self.p('save_dir'), 'fetches.jsonl'), 'a') as f:
            f.write(json.dumps(rec, ensure_ascii=False) + '\n')
        self.get_logger().info(f'반출 기록: {rec["result"]} {rec["duration_s"]}초')

    def on_poses(self, msg):
        for pose in msg.pose:
            if pose.name == self.p('robot_name'):
                q = pose.orientation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                with self.lock:
                    self.robot = (pose.position.x, pose.position.y, yaw)
                return

    # ------------------------------------------------------------------ 사건
    def step(self):
        now = time.monotonic()
        with self.lock:
            robot = self.robot
        if robot is not None:
            self.poses.append((now, round(robot[0], 2), round(robot[1], 2), round(math.degrees(robot[2]))))
        # 최근 buffer_sec만 남김. 단 열린 사건·내보내기 기다리는 사건의 앞 pre_sec 구간은 지우지 않음
        keep = now - self.p('buffer_sec')
        for c in ([self.incident] if self.incident else []) + self.closing:
            keep = min(keep, c['t0'] - self.p('pre_sec'))
        for dq in (self.events, self.poses):
            while dq and dq[0][0] < keep:
                dq.popleft()

        active = {k for k, v in self.flags.items() if v} | set(self.oneshot)
        self.oneshot.clear()
        if self.flags['safety_stop']:
            self.safety_t = now
        # 대기 중에 사람이 앞을 지나간 것은 사건이 아님 (쓰러진 사람은 사건). 관문 막힘도 그 때문이면 뺌
        fallen = self.last_alert and self.last_alert[1].type == 'PERSON_FALLEN' and now - self.last_alert[0] < 4.0
        if not self.on_duty and not fallen and now - self.safety_t < 3.0:
            active -= {'safety_stop', 'gate'}
        if now - self.t_start < self.p('startup_grace'):
            active = set()

        inc = self.incident
        if inc is None and active:
            self.open_incident(now, active)
        elif inc is not None:
            inc['triggers'] |= active
            if active:
                inc['clear_since'] = None
            elif inc['clear_since'] is None:
                inc['clear_since'] = now
            if ((inc['clear_since'] is not None and now - inc['clear_since'] >= self.p('end_hold'))
                    or now - inc['t0'] >= self.p('max_incident')):
                self.close_incident(now)

        for c in list(self.closing):
            if c['vlm_future'] is None or c['vlm_future'].done() or now - c['t_end'] > self.p('vlm_wait'):
                self.closing.remove(c)
                self.emit(c)

    def context_text(self):
        parts = []
        if self.stage:
            parts.append(f'반출 단계 {self.stage}')
        if self.last_alert and time.monotonic() - self.last_alert[0] < 3.0:
            a = self.last_alert[1]
            d = f', 거리 {a.distance:.1f} m(라이다)' if a.distance >= 0 else ''
            parts.append(f'안전 경보 [{LEVEL_KR.get(a.level, a.level)}] {a.type}{d}: {a.message}')
        on = [TRIGGER_KR[k] for k, v in self.flags.items() if v]
        if on:
            parts.append('정지 이유: ' + ', '.join(on))
        return '; '.join(parts)

    def open_incident(self, now, active):
        inc_id = datetime.now().strftime('%Y%m%d_%H%M%S')
        self.incident = {'id': inc_id, 't0': now, 'start': now_iso(), 'triggers': set(active), 'clear_since': None,
                         'stage_at_start': self.stage, 'context': self.context_text(), 'vlm_future': None, 'vlm': None}
        self.get_logger().warn(f'사건 시작 {inc_id}: {", ".join(TRIGGER_KR[k] for k in active)} — {self.incident["context"]}')
        if self.p('vlm_on_incident'):
            if self.vlm.service_is_ready():
                req = AskCamera.Request(question='지금 지게차 앞에 무엇이 있고, 지게차가 멈춘 이유와 관련 있어 보이는 것은?',
                                        context=self.incident['context'])
                self.incident['vlm_request'] = req.question
                self.incident['vlm_future'] = self.vlm.call_async(req)
            else:
                self.incident['vlm'] = {'success': False, 'error': 'VLM 서비스 없음 (/forklift/ask_camera)'}

    def close_incident(self, now):
        inc, self.incident = self.incident, None
        inc['t_end'] = now
        inc['end'] = now_iso()
        self.closing.append(inc)

    def emit(self, inc):
        t0 = inc['t0']
        lo = t0 - self.p('pre_sec')
        out = {
            'id': inc['id'], 'start': inc['start'], 'end': inc['end'],
            'duration_s': round(inc['t_end'] - t0, 1),
            'triggers': [TRIGGER_KR[k] for k in sorted(inc['triggers'])],
            'stage_at_start': inc['stage_at_start'],
            'context_at_start': inc['context'],
            'events': [dict(t=round(m - t0, 1), time=iso, kind=k, **d)
                       for m, iso, k, d in self.events if lo <= m <= inc['t_end']],
            'poses': [[round(m - t0, 1), x, y, yaw] for i, (m, x, y, yaw) in enumerate(self.poses)
                      if lo <= m <= inc['t_end'] and i % 2 == 0],          # 1 Hz로 줄임
            'vlm': inc['vlm'],
        }
        f = inc['vlm_future']
        if f is not None:
            if f.done() and f.result() is not None:
                r = f.result()
                out['vlm'] = {'question': inc.get('vlm_request', ''), 'success': r.success, 'answer': r.answer,
                              'error': r.error, 'latency_s': round(r.latency, 1), 'image_path': r.image_path}
            else:
                out['vlm'] = {'success': False, 'error': f'VLM 답이 {self.p("vlm_wait"):.0f}초 안에 안 옴'}
        self.publish_json(self.inc_pub, out)
        path = os.path.join(self.p('save_dir'), f'incident_{inc["id"]}.json')
        with open(path, 'w') as fp:
            json.dump(out, fp, ensure_ascii=False, indent=1)
        vlm = out['vlm'] or {}
        self.get_logger().info(f'사건 끝 {inc["id"]}: {out["duration_s"]}초, {", ".join(out["triggers"])}, '
                               f'기록 {len(out["events"])}개, VLM ' + (vlm.get('answer') if vlm.get('success')
                                                                    else f'실패: {vlm.get("error")}') + f' → {path}')

    def publish_json(self, pub, obj):
        pub.publish(String(data=json.dumps(obj, ensure_ascii=False)))


def main():
    rclpy.init()
    node = EventRecorder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
