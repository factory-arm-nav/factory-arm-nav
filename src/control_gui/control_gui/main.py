"""전체 관제 GUI (지게차 담당).

왼쪽: 공장 지도 (배경: 도면 / 라이다 지도 / Gazebo 사진). 지도를 두 번 누르면 지게차가 그곳으로 간다.
오른쪽 탭
  상태       : 지게차 위치·위치 추정·미션, 색별 재고, 경보 이력
  조종       : 반출 미션(색 4개 버튼·단계·진행률·취소), 목적지 버튼(팔레트 4·출고장 4·대기점), 7곳 순회, 멈춤,
               진행 표시, 위치 다시 잡기. 반출 미션 중에는(에이전트·터미널이 시작한 것 포함) 목적지 버튼·지도 클릭을 막음
  시뮬레이션 : 시뮬레이션 켜기·끄기 (사람 3명 포함, Gazebo 3D 창)
  에이전트   : 지게차 에이전트에 묻기, 반출 제안 승인, 사건 보고서 (D-124)
아래: 비상정지 — 누르면 /e_stop 잠금(지게차 즉시 정지, 반출 미션은 일시 정지), 다시 누르면 해제 (D-119)

실행 (워크스페이스 루트, 빌드·source 후 가상환경을 켜고)
  source .venv/bin/activate
  ros2 run --prefix python3 control_gui control_gui
  ros2 run --prefix python3 control_gui control_gui --screenshot out.png --after 15 --background map --tab 조종
"""
import argparse
import math
import os
import sys

import yaml
from ament_index_python.packages import get_package_share_directory
from factory_gui_common.layout import load_layout, room_bounds
from factory_gui_common.ros_qt_bridge import RosQtBridge
from PySide6.QtCore import QElapsedTimer, Qt, QTimer
from PySide6.QtGui import QFont, QImage, QPixmap
from PySide6.QtWidgets import (QApplication, QButtonGroup, QCheckBox, QGridLayout, QGroupBox, QHBoxLayout,
                               QLabel, QListWidget, QMainWindow, QMessageBox, QProgressBar, QPushButton, QRadioButton,
                               QTabWidget, QVBoxLayout, QWidget)

from control_gui.agent_panel import AgentPanel
from control_gui.commander import ForkliftCommander
from control_gui.map_view import MapView
from control_gui.sim_process import LOG_DIR, SimProcess, find_external, stop_external

COLORS = [('BLUE', '파랑', '#1f5fd1'), ('RED', '빨강', '#d62b2b'), ('GREEN', '초록', '#2e9b3c'),
          ('YELLOW', '노랑', '#e0b400')]   # Inventory.counts 순서와 같음
PALLET_BUTTONS = [('BLUE', '파랑'), ('YELLOW', '노랑'), ('RED', '빨강'), ('GREEN', '초록')]
LEVEL_NAME = {0: '정보', 1: '주의', 2: '위험'}
STAGE_NAME = {'TO_ZONE': '구역으로 이동', 'ALIGN': '정렬·포크 넣기', 'LIFT': '들기',
              'LEAVE_ZONE': '구역 빠져나오기·빈 팔레트 스폰', 'TO_OUTBOUND': '출고장으로 이동', 'DROP': '내려놓기',
              'RETURN': '대기점으로 복귀', 'PAUSED_SAFETY': '안전 정지 — 기다리는 중'}
PHOTO_DIR = os.path.expanduser('~/.cache/factory_amr_nav')
BACKGROUNDS = [('plan', '도면'), ('map', '라이다 지도'), ('photo', 'Gazebo 사진')]


def load_photo():
    """make_topview.py가 만든 Gazebo 사진과 좌표 범위. 없으면 None."""
    meta = os.path.join(PHOTO_DIR, 'topview.yaml')
    if not os.path.exists(meta):
        return None
    with open(meta) as f:
        m = yaml.safe_load(f)
    img = QImage(os.path.join(PHOTO_DIR, m['image']))
    if img.isNull():
        return None
    b = m['bounds']
    return img, (b['x_min'], b['y_min'], b['x_max'], b['y_max'])


def load_zone():
    with open(os.path.join(get_package_share_directory('factory_gazebo'), 'config', 'zone_poses.yaml')) as f:
        return yaml.safe_load(f)


def destinations(zone):
    """목적지 사전: 이름 → (x, y, yaw). 팔레트는 진입 직전 위치, 출고장은 칸 앞."""
    d = {}
    for key, kr in PALLET_BUTTONS:
        p = zone['pallets'][key]['pre_dock']
        d[f'{kr} 팔레트 앞'] = (p['x'], p['y'], p['yaw'])
    ob = zone['outbound']
    for i, s in enumerate(ob['slots'], 1):
        d[f'출고장 O{i} 앞'] = (ob['pre_drop_x'], s['y'], ob['pre_drop_yaw'])
    sb = zone['standby']
    d['대기점'] = (sb['x'], sb['y'], sb['yaw'])
    return d


TABS = ['상태', '조종', '시뮬레이션', '에이전트']
TOUR = ['파랑 팔레트 앞', '노랑 팔레트 앞', '빨강 팔레트 앞', '초록 팔레트 앞', '출고장 O1 앞', '출고장 O4 앞', '대기점']


class ControlWindow(QMainWindow):
    def __init__(self, bridge: RosQtBridge, background: str = 'plan'):
        super().__init__()
        self.setWindowTitle('공장 관제 — 지게차·분류 셀')
        self.resize(1460, 920)
        self.zone = load_zone()
        self.dest = destinations(self.zone)
        self.cmd = ForkliftCommander(bridge)
        self.sim = SimProcess()
        self._external = []            # 다른 곳(터미널 등)에서 띄운 우리 시뮬레이션 [(pid, pgid, 설명)]
        self._ext_stopping = False     # 그것을 끄는 중
        self._pose = None
        self._fetch_active = False      # 반출 미션 진행 중 (누가 시작했든)
        self._fetch_ready = False       # 반출 미션 서버가 떠 있음
        shapes = load_layout()
        self.map_view = MapView(self.zone, shapes, room_bounds(shapes), load_photo())

        # ---- 지도 위: 배경 고르기 ----
        bg_bar = QHBoxLayout()
        bg_bar.addWidget(QLabel('배경:'))
        self.bg_group = QButtonGroup(self)
        for key, text in BACKGROUNDS:
            rb = QRadioButton(text)
            rb.setProperty('mode', key)
            if key == 'photo' and self.map_view._photo is None:
                rb.setEnabled(False)
                rb.setToolTip('사진 없음: python3 src/factory_gazebo/scripts/make_topview.py 실행')
            self.bg_group.addButton(rb)
            bg_bar.addWidget(rb)
            if key == background:
                rb.setChecked(True)
        bg_bar.addSpacing(20)
        self.chk_people = QCheckBox('사람 표시 (시뮬레이션 정답 위치)')
        self.chk_people.setToolTip('Gazebo가 알려 주는 걷는 사람의 실제 위치입니다.\n'
                                   '실제 공장에는 없는 정보라, 2주차에 지게차 카메라·라이다로 찾은 사람을 따로 표시합니다.')
        self.chk_people.toggled.connect(lambda on: self.map_view.set_show_people(on))
        bg_bar.addWidget(self.chk_people)
        bg_bar.addStretch(1)
        bg_bar.addWidget(QLabel('지도를 두 번 누르면 지게차가 그곳으로 갑니다'))
        self.bg_group.buttonClicked.connect(lambda b: self.map_view.set_mode(b.property('mode')))
        self.map_view.set_mode(background)

        # ---- 오른쪽: 탭 ----
        self.tabs = QTabWidget()
        self.tabs.addTab(self._build_status_tab(), '상태')
        self.tabs.addTab(self._build_drive_tab(), '조종')
        self.tabs.addTab(self._build_sim_tab(), '시뮬레이션')
        self.agent = AgentPanel(bridge, self.cmd.fetch)
        self.tabs.addTab(self.agent, '에이전트')

        self.bridge = bridge
        self.btn_estop = QPushButton('비상정지')
        self.btn_estop.setMinimumHeight(60)
        self.btn_estop.setToolTip('누르면 지게차가 바로 멈추고(/e_stop 잠금) 반출 미션은 일시 정지합니다. 다시 누르면 해제')
        self._e_stop = False
        self._style_estop(False)
        self.btn_estop.clicked.connect(lambda: self.bridge.set_e_stop(not self._e_stop))

        right = QWidget()
        rv = QVBoxLayout(right)
        rv.setContentsMargins(0, 0, 0, 0)
        rv.addWidget(self.tabs, stretch=1)
        rv.addWidget(self.btn_estop)
        right.setFixedWidth(420)
        left = QWidget()
        lv = QVBoxLayout(left)
        lv.setContentsMargins(0, 0, 0, 0)
        lv.addLayout(bg_bar)
        lv.addWidget(self.map_view, stretch=1)
        center = QWidget()
        h = QHBoxLayout(center)
        h.addWidget(left, stretch=1)
        h.addWidget(right)
        self.setCentralWidget(center)
        self.statusBar().showMessage('ROS 연결 중…')

        # ---- ROS → 화면 ----
        bridge.map_received.connect(self.map_view.set_map)
        bridge.map_received.connect(lambda m: self.statusBar().showMessage(
            f'지도 받음: {m.image.shape[1]} × {m.image.shape[0]}칸, {m.resolution:.2f} m/칸'))
        bridge.robot_pose.connect(self.map_view.set_pose)
        bridge.robot_pose.connect(self._on_pose)
        bridge.pose_lost.connect(self.map_view.set_pose_lost)
        bridge.pose_lost.connect(self._on_pose_lost)
        bridge.path_received.connect(self.map_view.set_path)
        bridge.inventory_received.connect(self._on_inventory)
        bridge.safety_alert.connect(self._on_alert)
        bridge.e_stop_state.connect(self._on_e_stop)
        bridge.pose_image.connect(self._on_pose_image)
        bridge.time_reset.connect(self._on_time_reset)
        bridge.people_received.connect(self.map_view.set_people)
        bridge.people_event.connect(self._on_people_event)
        bridge.sim_time.connect(self._on_sim_time)
        self.cmd.nav_started.connect(self._on_nav_started)
        self.cmd.nav_feedback.connect(self._on_nav_feedback)
        self.cmd.nav_finished.connect(self._on_nav_finished)
        self.cmd.nav_server.connect(self._on_nav_server)
        self.cmd.tour_progress.connect(lambda i, n: self.lbl_tour.setText(f'순회 {i}/{n}' if n else ''))
        self.cmd.fetch_server.connect(self._on_fetch_server)
        self.cmd.fetch_active.connect(self._on_fetch_active)
        self.cmd.fetch_feedback.connect(self._on_fetch_feedback)
        self.cmd.fetch_finished.connect(self._on_fetch_finished)
        self.cmd.interlock.connect(self._on_interlock)
        self.map_view.goal_clicked.connect(self._on_map_click)

        self._sim_timer = QTimer(self)
        self._sim_timer.timeout.connect(self._refresh_sim_state)
        self._sim_timer.start(1000)
        self._nav_ready = False
        self._set_drive_enabled(False)

    # ================= 탭 만들기 =================
    def _build_status_tab(self):
        w = QWidget()
        v = QVBoxLayout(w)
        big = QFont()
        big.setPointSize(11)

        box = QGroupBox('지게차 상태')
        g = QGridLayout(box)
        self.lbl_pos = QLabel('—')
        self.lbl_yaw = QLabel('—')
        self.lbl_loc = QLabel('위치 추정 기다리는 중')
        self.lbl_mission = QLabel('대기')
        self.lbl_interlock = QLabel('신호 없음')
        self.lbl_interlock.setWordWrap(True)
        for r, (k, lab) in enumerate([('위치 (m)', self.lbl_pos), ('방향', self.lbl_yaw),
                                      ('위치 추정', self.lbl_loc), ('주행', self.lbl_mission),
                                      ('인터록', self.lbl_interlock)]):
            g.addWidget(QLabel(k), r, 0)
            lab.setFont(big)
            g.addWidget(lab, r, 1)
        v.addWidget(box)

        box = QGroupBox('색별 재고 (/inventory)')
        g = QGridLayout(box)
        self.lbl_inv = {}
        for c, (key, kr, hexcol) in enumerate(COLORS):
            name = QLabel(kr)
            name.setStyleSheet(f'color: {hexcol}; font-weight: bold;')
            val = QLabel('—')
            val.setFont(big)
            g.addWidget(name, 0, c)
            g.addWidget(val, 1, c)
            self.lbl_inv[key] = val
        self.lbl_sort = QLabel('분류 상태: 신호 없음 (성민 쪽 분류 관리자가 보냄)')
        self.lbl_sort.setWordWrap(True)
        g.addWidget(self.lbl_sort, 2, 0, 1, 4)
        v.addWidget(box)

        box = QGroupBox('전방 카메라 — 자세추정 (/safety/pose_image)')
        bv = QVBoxLayout(box)
        self.lbl_cam = QLabel('영상 없음 (안전 모니터가 꺼져 있거나 시뮬레이션 전)')
        self.lbl_cam.setAlignment(Qt.AlignCenter)
        self.lbl_cam.setFixedSize(384, 288)
        self.lbl_cam.setStyleSheet('background:#222; color:#bbb;')
        bv.addWidget(self.lbl_cam, alignment=Qt.AlignCenter)
        v.addWidget(box)

        box = QGroupBox('경보 이력 (/safety/alert)')
        bv = QVBoxLayout(box)
        self.alerts = QListWidget()
        bv.addWidget(self.alerts)
        v.addWidget(box, stretch=1)
        return w

    def _build_drive_tab(self):
        w = QWidget()
        v = QVBoxLayout(w)

        self.lbl_nav = QLabel('Nav2: 꺼짐 — [시뮬레이션] 탭에서 시작하세요')
        self.lbl_nav.setStyleSheet('font-weight: bold; color: #c62828;')
        v.addWidget(self.lbl_nav)

        box = QGroupBox('반출 미션 (팔레트 → 출고장 → 대기점)')
        g = QGridLayout(box)
        self.fetch_buttons = {}    # 색 키 → 버튼
        for c, (key, kr) in enumerate(PALLET_BUTTONS):
            b = QPushButton(f'{kr} 반출')
            self.fetch_buttons[key] = b
            b.setStyleSheet(f"color: {dict((k, h) for k, _, h in COLORS)[key]}; font-weight: bold;")
            b.clicked.connect(lambda _=False, k=key: self.cmd.fetch(k))
            g.addWidget(b, 0, c)
        self.lbl_fetch = QLabel('—')
        self.lbl_fetch.setWordWrap(True)
        self.bar_fetch = QProgressBar()
        self.bar_fetch.setRange(0, 100)
        self.bar_fetch.setValue(0)
        self.btn_fetch_cancel = QPushButton('반출 취소')
        self.btn_fetch_cancel.setToolTip('진행 중인 반출 미션을 취소합니다 (에이전트·터미널에서 시작한 것도).\n'
                                         '팔레트를 들고 있었다면 그 자리에 내려놓습니다.')
        self.btn_fetch_cancel.clicked.connect(self.cmd.cancel_fetch)
        self.btn_fetch_cancel.setEnabled(False)
        g.addWidget(QLabel('단계'), 1, 0)
        g.addWidget(self.lbl_fetch, 1, 1, 1, 3)
        g.addWidget(self.bar_fetch, 2, 0, 1, 3)
        g.addWidget(self.btn_fetch_cancel, 2, 3)
        v.addWidget(box)

        box = QGroupBox('지게차 보내기 (Nav2)')
        g = QGridLayout(box)
        self.dest_buttons = {}     # 목적지 이름 → 버튼 (자동 확인 스크립트가 누를 때도 씀)
        g.addWidget(QLabel('팔레트 앞'), 0, 0)
        for c, (key, kr) in enumerate(PALLET_BUTTONS):
            b = QPushButton(kr)
            self.dest_buttons[f'{kr} 팔레트 앞'] = b
            b.setStyleSheet(f"color: {dict((k, h) for k, _, h in COLORS)[key]}; font-weight: bold;")
            b.clicked.connect(lambda _=False, n=f'{kr} 팔레트 앞': self._go(n))
            g.addWidget(b, 0, c + 1)
        g.addWidget(QLabel('출고장 앞'), 1, 0)
        for i in range(1, 5):
            b = QPushButton(f'O{i}')
            self.dest_buttons[f'출고장 O{i} 앞'] = b
            b.clicked.connect(lambda _=False, n=f'출고장 O{i} 앞': self._go(n))
            g.addWidget(b, 1, i)
        b = QPushButton('대기점')
        self.dest_buttons['대기점'] = b
        b.clicked.connect(lambda: self._go('대기점'))
        g.addWidget(b, 2, 1, 1, 2)
        b = self.btn_tour = QPushButton('7곳 순회')
        b.setToolTip(' → '.join(TOUR))
        b.clicked.connect(lambda: self.cmd.start_tour([(n, *self.dest[n]) for n in TOUR]))
        g.addWidget(b, 2, 3, 1, 2)
        stop = self.btn_nav_stop = QPushButton('멈춤 (주행·반출 취소)')
        stop.setStyleSheet('font-weight: bold; color: #c62828;')
        stop.clicked.connect(self._on_stop_clicked)
        g.addWidget(stop, 3, 0, 1, 5)
        v.addWidget(box)

        box = QGroupBox('진행')
        g = QGridLayout(box)
        self.lbl_goal = QLabel('—')
        self.lbl_remain = QLabel('—')
        self.lbl_result = QLabel('—')
        self.lbl_tour = QLabel('')
        for r, (k, lab) in enumerate([('목적지', self.lbl_goal), ('남은 거리·시간', self.lbl_remain),
                                      ('결과', self.lbl_result), ('', self.lbl_tour)]):
            g.addWidget(QLabel(k), r, 0)
            g.addWidget(lab, r, 1)
        v.addWidget(box)

        box = QGroupBox('위치 다시 잡기')
        bv = QVBoxLayout(box)
        b = self.btn_reloc = QPushButton('대기점에 있다고 알려 주기 (AMCL 초기 위치)')
        b.setToolTip('위치 추정이 틀어졌을 때, 지게차를 대기점에 둔 상태에서 누르세요')
        sb = self.zone['standby']
        b.clicked.connect(lambda: self.cmd.set_initial_pose(sb['x'], sb['y'], sb['yaw']))
        bv.addWidget(b)
        v.addWidget(box)
        v.addStretch(1)
        return w

    def _build_sim_tab(self):
        w = QWidget()
        v = QVBoxLayout(w)
        box = QGroupBox('시뮬레이션 (Gazebo + 지게차 + Nav2)')
        g = QGridLayout(box)
        self.chk_person = QCheckBox('걷는 사람 3명 포함')
        self.chk_gzwin = QCheckBox('Gazebo 3D 창 보기 (CPU 렌더링이라 느림)')
        self.chk_stop_on_close = QCheckBox('관제 GUI를 닫을 때 시뮬레이션도 끄기')
        self.chk_stop_on_close.setChecked(True)
        g.addWidget(self.chk_person, 0, 0, 1, 3)
        g.addWidget(self.chk_gzwin, 1, 0, 1, 3)
        self.btn_sim_start = QPushButton('시작')
        self.btn_sim_restart = QPushButton('다시 시작')
        self.btn_sim_stop = QPushButton('종료')
        self.btn_sim_start.clicked.connect(lambda: self._sim_start())
        self.btn_sim_restart.clicked.connect(self._sim_restart)
        self.btn_sim_stop.clicked.connect(self._on_sim_stop_clicked)
        g.addWidget(self.btn_sim_start, 2, 0)
        g.addWidget(self.btn_sim_restart, 2, 1)
        g.addWidget(self.btn_sim_stop, 2, 2)
        self.lbl_sim = QLabel('상태: 확인 중')
        self.lbl_sim.setWordWrap(True)
        g.addWidget(self.lbl_sim, 3, 0, 1, 3)
        g.addWidget(self.chk_stop_on_close, 4, 0, 1, 3)
        v.addWidget(box)

        pbox = QGroupBox('걷는 사람 (사람 포함으로 시작했을 때)')
        pv = QVBoxLayout(pbox)
        self.btn_surprise = QPushButton('돌발 보행자 (긴급제동 시험)')
        self.btn_surprise.setToolTip('60초 안에, 가까이 있는 사람이 달리는 지게차 앞으로 뛰어듭니다.\n'
                                     '지게차가 달리고 있지 않으면 달릴 때까지 기다립니다.')
        self.btn_surprise.clicked.connect(self._on_surprise)
        pv.addWidget(self.btn_surprise)
        self.lbl_people = QLabel('사람 움직임: —')
        self.lbl_people.setWordWrap(True)
        pv.addWidget(self.lbl_people)
        v.addWidget(pbox)

        note = QLabel('• 사람 포함·Gazebo 창 설정은 시작할 때 정해집니다. 바꾸면 [다시 시작]을 누르세요.\n'
                      '• 터미널 등 다른 곳에서 띄운 시뮬레이션도 [종료]로 끌 수 있습니다.\n'
                      '  관제 GUI가 그 실행 안에서 떠 있었다면 GUI 창도 같이 닫힙니다.\n'
                      f'• 실행 기록: {LOG_DIR}/sim.log')
        note.setWordWrap(True)
        note.setStyleSheet('color: #555;')
        v.addWidget(note)
        v.addStretch(1)
        return w

    # ================= 조종 =================
    def _go(self, name):
        x, y, yaw = self.dest[name]
        self.cmd.clear_tour()          # 순회 중에 다른 목적지를 누르면 순회는 멈춤
        self._send(name, x, y, yaw)

    def _send(self, name, x, y, yaw):
        self.cmd.go_to(name, x, y, yaw)
        QTimer.singleShot(5000, lambda: self._check_response(name))

    def _check_response(self, name):
        if self.cmd.check_no_response() and self.lbl_goal.text() == name:
            self.lbl_result.setText(f'{name}: 응답 없음 (Nav2가 준비됐는지 확인)')
            self.lbl_result.setStyleSheet('color: #c62828; font-weight: bold;')

    def _on_stop_clicked(self):
        """[멈춤]: 반출 미션 중이면 미션을 취소(Nav2 목표는 미션 서버가 냄), 아니면 GUI가 보낸 주행을 취소."""
        if self._fetch_active:
            self.cmd.cancel_fetch()
        self.cmd.cancel()

    def _on_map_click(self, x, y):
        # 방향: 지금 위치에서 누른 곳을 바라보게
        yaw = math.atan2(y - self._pose[1], x - self._pose[0]) if self._pose else 0.0
        if not self._nav_ready:
            self.statusBar().showMessage('Nav2가 준비되지 않아 지도 클릭 주행을 할 수 없습니다', 4000)
            return
        if self._fetch_active:
            # 미션 중에 다른 목표를 보내면 미션 서버의 Nav2 목표가 바뀌어 미션이 실패함
            self.statusBar().showMessage('반출 미션 중이라 지도 클릭 주행을 막았습니다 (먼저 [반출 취소])', 4000)
            return
        self.cmd.clear_tour()
        self._send(f'지도 지점 ({x:.1f}, {y:.1f})', x, y, yaw)

    def _on_surprise(self):
        self.bridge.surprise_person()
        self.lbl_people.setText('사람 움직임: 돌발 요청함 (지게차가 달릴 때 뛰어듭니다)')

    def _on_people_event(self, text):
        self.lbl_people.setText(f'사람 움직임: {text}')
        if '돌발' in text or '놀라' in text:
            self.statusBar().showMessage(text, 5000)

    def _on_sim_time(self, t):
        if int(t) != getattr(self, '_title_sec', None):   # 창 제목은 1초에 한 번만
            self._title_sec = int(t)
            self.setWindowTitle(f'공장 관제 — 시뮬레이션 시간 {t:6.0f} s')

    def _on_time_reset(self):
        """시뮬레이션을 다시 시작해 시간이 0으로 돌아감 → 이전 실행의 자취·경로·진행 표시 지우기."""
        self.map_view.reset_run()
        self.lbl_remain.setText('—')
        self.statusBar().showMessage('시뮬레이션 시간이 처음으로 돌아감 (다시 시작) → 화면 초기화', 5000)

    def _on_nav_started(self, name):
        self.lbl_goal.setText(name)
        self.lbl_result.setText('가는 중…')
        self.lbl_result.setStyleSheet('')
        self.lbl_mission.setText(f'→ {name}')

    def _on_nav_feedback(self, dist, eta, recov):
        # Nav2 피드백은 초당 10~20번 온다 → 글자 갱신은 0.25초에 한 번만 (화면 스레드를 덜 쓰게)
        if not hasattr(self, '_fb_clock'):
            self._fb_clock = QElapsedTimer()
            self._fb_clock.start()
        elif self._fb_clock.elapsed() < 250:
            return
        self._fb_clock.restart()
        extra = f', 복구 동작 {recov}회' if recov else ''
        self.lbl_remain.setText(f'{dist:.1f} m, 약 {eta:.0f}초{extra}')

    def _on_nav_finished(self, name, result):
        ok = result == '도착'
        self.lbl_result.setText(f'{name}: {result}')
        self.lbl_result.setStyleSheet(f"color: {'#2e7d32' if ok else '#c62828'}; font-weight: bold;")
        self.lbl_mission.setText('대기' if ok else f'{result}')
        if ok:
            self.lbl_remain.setText('0 m')

    # ================= 반출 미션 =================
    def _on_fetch_server(self, up):
        if up != self._fetch_ready:
            self._fetch_ready = up
            self._set_drive_enabled(self._nav_ready)

    def _on_fetch_active(self, active):
        self._fetch_active = active
        self.btn_fetch_cancel.setEnabled(active)
        if active:
            self.cmd.clear_tour()
            self.lbl_fetch.setStyleSheet('')
            self.bar_fetch.setValue(0)
            self.lbl_mission.setText('반출 미션 중')
        self._set_drive_enabled(self._nav_ready)

    def _on_fetch_feedback(self, stage, progress):
        name = STAGE_NAME.get(stage, stage)
        self._set_text(self.lbl_fetch, name)
        self.lbl_fetch.setStyleSheet('color: #c62828; font-weight: bold;' if stage == 'PAUSED_SAFETY' else '')
        self.bar_fetch.setValue(int(progress * 100))
        self.lbl_mission.setText(f'반출: {name}')

    def _on_fetch_finished(self, color, ok, text):
        kr = dict((k, n) for k, n, _ in COLORS).get(color, '')
        self.lbl_fetch.setText(f"{kr + ' ' if kr else ''}반출 {text}")
        self.lbl_fetch.setStyleSheet(f"color: {'#2e7d32' if ok else '#c62828'}; font-weight: bold;")
        if ok:
            self.bar_fetch.setValue(100)
        self.lbl_mission.setText('대기' if ok else f'반출 {text}'[:40])

    def _on_interlock(self, m):
        """지게차가 작업 중인 통로의 팔레트에는 팔이 놓지 않음 (D-114, D-122). 2 Hz로 옴 → 바뀔 때만 다시 그림."""
        colors = [k for (k, _, _), b in zip(COLORS, m.blocked) if b]
        self.map_view.set_interlock(colors)
        kr = dict((k, n) for k, n, _ in COLORS)
        text = (f"{', '.join(kr[c] for c in colors)} 팔레트 팔 금지 — {m.reason}" if colors else '없음 (팔이 모든 팔레트에 놓을 수 있음)')
        self._set_text(self.lbl_interlock, text)
        on = bool(colors)
        if getattr(self, '_interlock_on', None) != on:
            self._interlock_on = on
            self.lbl_interlock.setStyleSheet('color: #d50000; font-weight: bold;' if on else '')

    # ================= 시뮬레이션 =================
    def _sim_start(self, restarting: bool = False):
        # 다시 시작 직후에는 Nav2 연결 표시가 1초쯤 남아 있으므로 '다른 곳에서 실행 중' 검사를 건너뜀
        if not restarting and self._nav_ready and not self.sim.running:
            self.lbl_sim.setText('상태: 다른 곳에서 띄운 시뮬레이션이 이미 돌고 있습니다. 먼저 그것을 끄세요.')
            return
        self.sim.start(self.chk_person.isChecked(), self.chk_gzwin.isChecked())
        self.chk_people.setChecked(self.chk_person.isChecked())   # 사람 넣고 시작하면 지도에도 표시
        self._nav_ready = False
        self._set_drive_enabled(False)
        self._refresh_sim_state()

    def _on_sim_stop_clicked(self):
        """[종료]: GUI가 켠 시뮬레이션이면 바로 끄고, 다른 곳에서 띄운 것이면 확인한 뒤 그 실행 전체를 끈다."""
        if self.sim.running:
            self._sim_stop()
            return
        ext = find_external(exclude_pgids=self._own_pgids())
        if not ext:
            self._refresh_sim_state()
            return
        with_gui = os.getpgid(0) in {pgid for _, pgid, _ in ext}
        msg = ('다른 곳(터미널 등)에서 띄운 시뮬레이션을 끕니다.\n\n'
               + '\n'.join(f'• {desc} (PID {pid})' for pid, _, desc in ext)
               + ('\n\n관제 GUI도 이 실행 안에서 떠 있어서 같이 닫힙니다.' if with_gui else ''))
        if QMessageBox.question(self, '시뮬레이션 종료', msg) != QMessageBox.Yes:
            return
        self.cmd.cancel()
        for pgid in {pgid for _, pgid, _ in ext}:
            stop_external(pgid)
        self._ext_stopping = True
        self._nav_ready = False
        self._set_drive_enabled(False)
        self._clear_robot_display()
        self._refresh_sim_state()

    def _own_pgids(self):
        """GUI가 직접 켠 시뮬레이션의 프로세스 그룹 (외부 목록에서 뺌)."""
        return {self.sim._proc.pid} if self.sim._proc is not None else set()

    def _sim_stop(self, then=None):
        """백그라운드에서 끄고(10초 남짓), 다 꺼지면 then()을 화면 스레드에서 실행."""
        self.cmd.cancel()
        self._after_stop = then
        self.sim.stop_async()
        self._nav_ready = False
        self._set_drive_enabled(False)
        self._clear_robot_display()
        self._refresh_sim_state()

    def _clear_robot_display(self):
        """이전 실행의 위치·경로·진행 표시가 남아 '준비된 것처럼' 보이지 않게 지움."""
        self.map_view.reset_run()
        self.map_view.set_interlock([])
        self.lbl_interlock.setText('신호 없음')
        self.lbl_pos.setText('—')
        self.lbl_yaw.setText('—')
        self.lbl_loc.setText('위치 추정 기다리는 중')
        self.lbl_loc.setStyleSheet('')
        self.lbl_remain.setText('—')

    def _sim_restart(self):
        self._sim_stop(then=lambda: self._sim_start(restarting=True))

    def _on_nav_server(self, ready):
        if self.sim.stopping:          # 끄는 중에는 이전 실행의 '준비됨'을 믿지 않음
            ready = False
        self._nav_ready = ready
        self._set_drive_enabled(ready)

    def _set_drive_enabled(self, ready):
        # 반출 미션 중에는 목적지·순회·위치 다시 잡기를 막음 (미션의 Nav2 목표·위치 추정을 흔들지 않게)
        for b in list(self.dest_buttons.values()) + [self.btn_tour, self.btn_reloc]:
            b.setEnabled(ready and not self._fetch_active)
        for b in self.fetch_buttons.values():
            b.setEnabled(ready and self._fetch_ready and not self._fetch_active)
        if ready and self._fetch_active:
            self.lbl_nav.setText('반출 미션 중 — 목적지 버튼·지도 클릭은 막힘 ([멈춤]이나 [반출 취소]로 취소)')
            self.lbl_nav.setStyleSheet('font-weight: bold; color: #1565c0;')
        elif ready:
            self.lbl_nav.setText('Nav2: 준비됨 — 목적지를 누르거나 지도를 두 번 누르세요')
            self.lbl_nav.setStyleSheet('font-weight: bold; color: #2e7d32;')
        elif self.sim.running or self.sim.stopping:
            self.lbl_nav.setText('Nav2: 준비 중… (시작 후 10초쯤)' if self.sim.running else 'Nav2: 끄는 중…')
            self.lbl_nav.setStyleSheet('font-weight: bold; color: #e08a00;')
        else:
            self.lbl_nav.setText('Nav2: 꺼짐 — [시뮬레이션] 탭에서 시작하세요')
            self.lbl_nav.setStyleSheet('font-weight: bold; color: #c62828;')

    def _refresh_sim_state(self):
        if self.sim.stopping:
            self.lbl_sim.setText('상태: 끄는 중… (10초쯤 걸림)')
            for b in (self.btn_sim_start, self.btn_sim_stop, self.btn_sim_restart):
                b.setEnabled(False)
            return
        then, self._after_stop = getattr(self, '_after_stop', None), None
        if then is not None:
            then()          # 다시 시작: 다 꺼진 뒤 시작
            return
        # 다른 곳에서 띄운 시뮬레이션 찾기 (/proc 읽기, 1초에 한 번이라 부담 작음)
        self._external = [] if self.sim.running else find_external(exclude_pgids=self._own_pgids())
        if self._ext_stopping:
            if self._external:
                self.lbl_sim.setText('상태: 다른 곳에서 띄운 시뮬레이션을 끄는 중… (10초쯤 걸림)')
                for b in (self.btn_sim_start, self.btn_sim_stop, self.btn_sim_restart):
                    b.setEnabled(False)
                return
            self._ext_stopping = False
        if self.sim.running:
            opts = ', '.join(t for t, on in (('사람 3명', self.sim.with_person), ('Gazebo 창', self.sim.gazebo_window)) if on)
            state = '준비됨 (Nav2 연결)' if self._nav_ready else '켜는 중… (10초쯤 걸림)'
            self.lbl_sim.setText(f"상태: {state}{' — ' + opts if opts else ''}")
        elif self._external:
            self.lbl_sim.setText('상태: 다른 곳(터미널 등)에서 띄운 시뮬레이션에 연결됨 — '
                                 + ', '.join(desc for _, _, desc in self._external))
        elif self._nav_ready:
            self.lbl_sim.setText('상태: 다른 곳(터미널 등)에서 띄운 시뮬레이션에 연결됨')
        else:
            self.lbl_sim.setText('상태: 꺼짐')
        self.btn_sim_start.setEnabled(not self.sim.running and not self._external)
        self.btn_sim_stop.setEnabled(self.sim.running or bool(self._external))
        self.btn_sim_restart.setEnabled(self.sim.running)

    # ================= 상태 표시 =================
    @staticmethod
    def _set_text(label, text):
        if label.text() != text:          # 같은 글자면 다시 그리지 않음 (위치는 10 Hz로 옴)
            label.setText(text)

    def _set_loc(self, text, ok):
        self._set_text(self.lbl_loc, text)
        if getattr(self, '_loc_ok', None) != ok:   # setStyleSheet는 비쌈(스타일 다시 계산·다시 그림) → 상태가 바뀔 때만
            self._loc_ok = ok
            self.lbl_loc.setStyleSheet(f"color: {'#2e7d32' if ok else '#c62828'}; font-weight: bold;")

    def _on_pose(self, x, y, yaw):
        self._pose = (x, y, yaw)
        self._set_text(self.lbl_pos, f'({x:+.2f}, {y:+.2f})')
        self._set_text(self.lbl_yaw, f'{math.degrees(yaw):+.0f}°')
        self._set_loc('정상', True)

    def _on_pose_lost(self, reason):
        # 글꼴에 이모지가 없어 네모로 보이므로 색 글자로 표시
        self._set_loc(f'위치 없음 ({reason})', False)

    def _on_inventory(self, inv):
        for (key, _, _), n in zip(COLORS, inv.counts):
            self.lbl_inv[key].setText(str(n))
        self.lbl_sort.setText(f'분류 상태: {inv.sort_state}  ({inv.processed}/{inv.target})')

    def _on_alert(self, a):
        self.alerts.insertItem(0, f'[{LEVEL_NAME.get(a.level, a.level)}] {a.type}  {a.message}')
        while self.alerts.count() > 200:
            self.alerts.takeItem(self.alerts.count() - 1)

    def _style_estop(self, on):
        if on:
            self.btn_estop.setText('비상정지 중 — 눌러서 해제')
            self.btn_estop.setStyleSheet('background:#ffeb3b; color:#b71c1c; font-size:20px; font-weight:bold;'
                                         'border:4px solid #b71c1c;')
        else:
            self.btn_estop.setText('비상정지')
            self.btn_estop.setStyleSheet('background:#c62828; color:white; font-size:20px; font-weight:bold;')

    def _on_e_stop(self, on):
        self._e_stop = on
        self._style_estop(on)
        self.statusBar().showMessage('비상정지 중: 지게차 정지' if on else '비상정지 해제')

    def _on_pose_image(self, img):
        h, w = img.shape[:2]
        q = QImage(img.data, w, h, img.strides[0], QImage.Format_BGR888)
        self.lbl_cam.setPixmap(QPixmap.fromImage(q).scaled(self.lbl_cam.size(), Qt.KeepAspectRatio,
                                                            Qt.SmoothTransformation))

    def shutdown(self):
        """창을 닫거나 프로그램이 끝날 때 한 번: 주행을 멈추고, GUI가 켠 시뮬레이션이면 같이 끈다."""
        if getattr(self, '_shut', False):
            return
        self._shut = True
        self.cmd.cancel_and_wait()
        if self.chk_stop_on_close.isChecked() and self.sim.running:
            self.sim.stop()

    def closeEvent(self, e):
        self.shutdown()
        super().closeEvent(e)


def main():
    ap = argparse.ArgumentParser(description='전체 관제 GUI')
    ap.add_argument('--screenshot', help='이 경로에 화면을 저장하고 종료 (확인용)')
    ap.add_argument('--after', type=float, default=10.0, help='--screenshot 저장까지 기다릴 초')
    ap.add_argument('--background', choices=[k for k, _ in BACKGROUNDS], default='plan', help='처음 배경')
    ap.add_argument('--tab', choices=TABS, default='상태', help='처음 탭')
    ap.add_argument('--goal', help="시작하고 Nav2가 준비되면 이 목적지로 보냄 (확인용, 예: '빨강 팔레트 앞')")
    args, _ = ap.parse_known_args()

    app = QApplication(sys.argv)
    bridge = RosQtBridge('control_gui')
    win = ControlWindow(bridge, args.background)
    bridge.start()
    win.cmd.start()
    win.agent.start()
    # 끌 때 순서: 주행 취소 → (GUI가 켠 시뮬레이션 끄기) → ROS 종료. 반대로 하면 진행 중이던 목표가 갈 곳을 잃어 오류
    app.aboutToQuit.connect(win.shutdown)
    app.aboutToQuit.connect(bridge.shutdown)
    win.tabs.setCurrentIndex(TABS.index(args.tab))
    win.show()

    if args.goal:
        def send_when_ready(ready, sent=[]):
            if ready and not sent:
                sent.append(True)
                win._go(args.goal)
        win.cmd.nav_server.connect(send_when_ready)

    if args.screenshot:
        def snap():
            win.grab().save(args.screenshot)
            print('화면 저장:', args.screenshot, flush=True)
            app.quit()
        QTimer.singleShot(int(args.after * 1000), snap)
    sys.exit(app.exec())


if __name__ == '__main__':
    main()
