"""관제 GUI '에이전트' 탭 (D-124): 지게차 에이전트에 묻고, 반출 제안을 승인하고, 사건 보고서를 본다.

  [질문 입력·빠른 질문] ──▶ /forklift/agent/ask (AskAgent) ──▶ 답 (몇 초 ~ 수십 초)
  답에 반출 제안(FETCH:<색>)이 있으면 [승인·실행] 버튼이 켜짐 → 누르면 관제 GUI가 반출 미션을 보냄
  /forklift/agent/report (사건 보고서, TRANSIENT_LOCAL) ──▶ 아래 목록

에이전트는 지게차를 직접 움직이지 않는다. 실행은 이 화면의 사람 승인으로만 (D-110).
"""
import html
import json

from factory_interfaces.srv import AskAgent
from PySide6.QtCore import QObject, Qt, Signal
from PySide6.QtWidgets import (QGridLayout, QGroupBox, QHBoxLayout, QLabel, QLineEdit, QListWidget, QPushButton,
                               QTextBrowser, QVBoxLayout, QWidget)
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

COLOR_KR = {'BLUE': '파랑', 'RED': '빨강', 'GREEN': '초록', 'YELLOW': '노랑'}
QUICK = ['지금 지게차 상태는?', '지게차 앞에 뭐가 보여?', '마지막으로 왜 멈췄어?', '반출 기록 요약해줘',
         '분류 셀은 어때?', '빨강 팔레트 반출해줘']


class AgentClient(QObject):
    """ROS 쪽: 서비스 호출·보고서 구독. RosQtBridge 노드(백그라운드 스레드)를 같이 쓰고 결과는 시그널로."""
    answered = Signal(str, object)     # 질문, AskAgent.Response 또는 None(실패)
    report = Signal(object)            # 보고서 dict
    server = Signal(bool)

    def __init__(self, bridge):
        super().__init__()
        self._bridge = bridge

    def start(self):
        n = self._bridge.node
        self._cli = n.create_client(AskAgent, '/forklift/agent/ask')
        n.create_subscription(String, '/forklift/agent/report', self._on_report, QoSProfile(
            depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        n.create_timer(1.0, lambda: self.server.emit(self._cli.service_is_ready()))

    def ask(self, q):
        if not self._cli.service_is_ready():
            self.answered.emit(q, None)
            return
        fut = self._cli.call_async(AskAgent.Request(question=q))
        fut.add_done_callback(lambda f: self.answered.emit(q, f.result() if f.exception() is None else None))

    def _on_report(self, m):
        try:
            self.report.emit(json.loads(m.data))
        except ValueError:
            pass


class AgentPanel(QWidget):
    """탭 화면. fetch(color) 함수를 받아 승인되면 부른다."""

    def __init__(self, bridge, fetch):
        super().__init__()
        self._fetch = fetch
        self._proposal = ''
        self._busy = False
        self.client = AgentClient(bridge)
        v = QVBoxLayout(self)

        self.lbl_state = QLabel('에이전트 기다리는 중 (시뮬레이션을 켜면 같이 뜸)')
        self.lbl_state.setWordWrap(True)
        v.addWidget(self.lbl_state)

        box = QGroupBox('묻기')
        bv = QVBoxLayout(box)
        g = QGridLayout()
        self.quick = []
        for i, q in enumerate(QUICK):
            b = QPushButton(q)
            b.clicked.connect(lambda _=False, q=q: self.ask(q))
            g.addWidget(b, i // 2, i % 2)
            self.quick.append(b)
        bv.addLayout(g)
        row = QHBoxLayout()
        self.edit = QLineEdit()
        self.edit.setPlaceholderText('질문을 쓰고 Enter (예: 초록 팔레트 들고 있어?)')
        self.edit.returnPressed.connect(lambda: self.ask(self.edit.text()))
        self.btn_ask = QPushButton('묻기')
        self.btn_ask.clicked.connect(lambda: self.ask(self.edit.text()))
        row.addWidget(self.edit, stretch=1)
        row.addWidget(self.btn_ask)
        bv.addLayout(row)
        v.addWidget(box)

        self.log = QTextBrowser()
        v.addWidget(self.log, stretch=2)

        prow = QHBoxLayout()
        self.lbl_prop = QLabel('제안 없음')
        self.lbl_prop.setWordWrap(True)
        self.btn_ok = QPushButton('승인·실행')
        self.btn_ok.setStyleSheet('font-weight:bold;')
        self.btn_no = QPushButton('무시')
        self.btn_ok.clicked.connect(self._approve)
        self.btn_no.clicked.connect(lambda: self._set_proposal(''))
        prow.addWidget(self.lbl_prop, stretch=1)
        prow.addWidget(self.btn_ok)
        prow.addWidget(self.btn_no)
        v.addLayout(prow)
        self._set_proposal('')

        box = QGroupBox('사건 보고서 (/forklift/agent/report)')
        bv = QVBoxLayout(box)
        self.reports = QListWidget()
        self.reports.setWordWrap(True)
        bv.addWidget(self.reports)
        v.addWidget(box, stretch=1)

        self.client.answered.connect(self._on_answer, Qt.QueuedConnection)
        self.client.report.connect(self._on_report, Qt.QueuedConnection)
        self.client.server.connect(self._on_server, Qt.QueuedConnection)
        self._server = False
        self._enable(False)

    def start(self):
        self.client.start()

    def _enable(self, on):
        for b in self.quick + [self.btn_ask]:
            b.setEnabled(on)
        self.edit.setEnabled(on)

    def _on_server(self, up):
        if up == self._server:
            return
        self._server = up
        self.lbl_state.setText('에이전트 연결됨 — 지게차는 직접 움직이지 않고, 반출은 제안만 합니다' if up
                               else '에이전트 없음 (시뮬레이션을 켜면 같이 뜸)')
        self._enable(up and not self._busy)

    def ask(self, q):
        q = q.strip()
        if not q or self._busy:
            return
        self._busy = True
        self._enable(False)
        self.edit.clear()
        self.log.append(f'<p><b>나:</b> {html.escape(q)}<br><i style="color:#888">생각 중…</i></p>')
        self.client.ask(q)

    def _on_answer(self, q, r):
        self._busy = False
        self._enable(self._server)
        if r is None:
            self.log.append('<p style="color:#c62828"><b>에이전트:</b> 응답 없음 (에이전트가 꺼져 있음)</p>')
            return
        if not r.success:
            self.log.append(f'<p style="color:#c62828"><b>에이전트:</b> {html.escape(r.error)}</p>')
            return
        meta = f'{r.backend}, {r.latency:.1f}초' + (f', 도구: {", ".join(r.tools_used)}' if r.tools_used else '')
        body = html.escape(r.answer).replace('\n', '<br>')
        self.log.append(f'<p><b>에이전트:</b> {body}<br><span style="color:#888">({html.escape(meta)})</span></p>')
        if r.proposed_action:
            self._set_proposal(r.proposed_action)

    def _set_proposal(self, action):
        self._proposal = action
        if action.startswith('FETCH:'):
            color = action.split(':', 1)[1]
            self.lbl_prop.setText(f'제안: <b>{COLOR_KR.get(color, color)} 팔레트 반출</b> — 승인하면 시작합니다')
        else:
            self.lbl_prop.setText('제안 없음')
        self.btn_ok.setEnabled(bool(action))
        self.btn_no.setEnabled(bool(action))

    def _approve(self):
        if self._proposal.startswith('FETCH:'):
            color = self._proposal.split(':', 1)[1]
            self._fetch(color)
            self.log.append(f'<p style="color:#2e7d32"><b>승인:</b> {COLOR_KR.get(color, color)} 반출 미션 보냄</p>')
        self._set_proposal('')

    def _on_report(self, d):
        text = (f'[{d.get("time", "")}] 사건 {d.get("incident_id", "")} ({d.get("backend", "")}, '
                f'{d.get("latency_s", 0)}초)\n{d.get("report", "")}')
        self.reports.insertItem(0, text)
