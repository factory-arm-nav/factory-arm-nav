"""전체 관제 GUI (지게차 담당).

1주차 뼈대: 공장 지도 + 지게차 실시간 위치 + Nav2 경로 + 구역 표시.
배경은 도면(기본) / 라이다 지도 / Gazebo 사진 중에서 버튼으로 고른다.
재고·경보·비상정지 칸은 자리만 잡아 두고, 2주차에 실제 동작을 연결한다.

실행 (워크스페이스 루트, 빌드·source 후 가상환경을 켜고)
  source .venv/bin/activate
  ros2 run control_gui control_gui
  ros2 run --prefix python3 control_gui control_gui --screenshot out.png --after 15 --background map
"""
import argparse
import math
import os
import sys

import yaml
from ament_index_python.packages import get_package_share_directory
from factory_gui_common.layout import load_layout, room_bounds
from factory_gui_common.ros_qt_bridge import RosQtBridge
from PySide6.QtCore import QTimer
from PySide6.QtGui import QFont, QImage
from PySide6.QtWidgets import (QApplication, QButtonGroup, QGridLayout, QGroupBox, QHBoxLayout, QLabel,
                               QListWidget, QMainWindow, QPushButton, QRadioButton, QVBoxLayout, QWidget)

from control_gui.map_view import MapView

COLORS = [('BLUE', '파랑', '#1f5fd1'), ('RED', '빨강', '#d62b2b'), ('GREEN', '초록', '#2e9b3c'),
          ('YELLOW', '노랑', '#e0b400')]   # Inventory.counts 순서와 같음
LEVEL_NAME = {0: '정보', 1: '주의', 2: '위험'}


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


class ControlWindow(QMainWindow):
    def __init__(self, bridge: RosQtBridge, background: str = 'plan'):
        super().__init__()
        self.setWindowTitle('공장 관제 — 지게차·분류 셀')
        self.resize(1400, 900)
        shapes, walkers = load_layout()
        self.map_view = MapView(load_zone(), shapes, walkers, room_bounds(shapes), load_photo())

        # ---- 배경 고르기 버튼 (지도 위) ----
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
        bg_bar.addStretch(1)
        self.bg_group.buttonClicked.connect(lambda b: self.map_view.set_mode(b.property('mode')))
        self.map_view.set_mode(background)

        # ---- 오른쪽 패널 ----
        side = QVBoxLayout()
        big = QFont()
        big.setPointSize(11)

        box = QGroupBox('지게차 상태')
        g = QGridLayout(box)
        self.lbl_pos = QLabel('—')
        self.lbl_yaw = QLabel('—')
        self.lbl_loc = QLabel('위치 추정 기다리는 중')
        self.lbl_mission = QLabel('대기 (반출 미션은 2주차에 연결)')
        for r, (k, w) in enumerate([('위치 (m)', self.lbl_pos), ('방향', self.lbl_yaw),
                                    ('위치 추정', self.lbl_loc), ('미션', self.lbl_mission)]):
            g.addWidget(QLabel(k), r, 0)
            w.setFont(big)
            g.addWidget(w, r, 1)
        side.addWidget(box)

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
        self.lbl_sort = QLabel('분류 상태: 신호 없음')
        g.addWidget(self.lbl_sort, 2, 0, 1, 4)
        side.addWidget(box)

        box = QGroupBox('경보 이력 (/safety/alert)')
        v = QVBoxLayout(box)
        self.alerts = QListWidget()
        v.addWidget(self.alerts)
        side.addWidget(box, stretch=1)

        self.btn_estop = QPushButton('비상정지')
        self.btn_estop.setMinimumHeight(64)
        self.btn_estop.setStyleSheet('background:#c62828; color:white; font-size:20px; font-weight:bold;')
        self.btn_estop.setEnabled(False)
        self.btn_estop.setToolTip('2주차: twist_mux lock(/e_stop)에 연결')
        side.addWidget(self.btn_estop)

        right = QWidget()
        right.setLayout(side)
        right.setFixedWidth(380)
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

        # ---- 시그널 연결 ----
        bridge.map_received.connect(self.map_view.set_map)
        bridge.map_received.connect(lambda m: self.statusBar().showMessage(
            f'지도 받음: {m.image.shape[1]} × {m.image.shape[0]}칸, {m.resolution} m/칸'))
        bridge.robot_pose.connect(self.map_view.set_pose)
        bridge.robot_pose.connect(self._on_pose)
        bridge.pose_lost.connect(self.map_view.set_pose_lost)
        bridge.pose_lost.connect(self._on_pose_lost)
        bridge.path_received.connect(self.map_view.set_path)
        bridge.inventory_received.connect(self._on_inventory)
        bridge.safety_alert.connect(self._on_alert)
        bridge.sim_time.connect(lambda t: self.setWindowTitle(f'공장 관제 — 시뮬레이션 시간 {t:7.1f} s'))

    def _on_pose(self, x, y, yaw):
        self.lbl_pos.setText(f'({x:+.2f}, {y:+.2f})')
        self.lbl_yaw.setText(f'{math.degrees(yaw):+.0f}°')
        self.lbl_loc.setText('정상')
        self.lbl_loc.setStyleSheet('color: #2e7d32; font-weight: bold;')

    def _on_pose_lost(self, reason):
        # 글꼴에 이모지가 없어 네모로 보이므로 색 글자로 표시
        self.lbl_loc.setText(f'위치 없음 ({reason})')
        self.lbl_loc.setStyleSheet('color: #c62828; font-weight: bold;')

    def _on_inventory(self, inv):
        for (key, _, _), n in zip(COLORS, inv.counts):
            self.lbl_inv[key].setText(str(n))
        self.lbl_sort.setText(f'분류 상태: {inv.sort_state}  ({inv.processed}/{inv.target})')

    def _on_alert(self, a):
        self.alerts.insertItem(0, f'[{LEVEL_NAME.get(a.level, a.level)}] {a.type}  {a.message}')


def main():
    ap = argparse.ArgumentParser(description='전체 관제 GUI')
    ap.add_argument('--screenshot', help='이 경로에 화면을 저장하고 종료 (확인용)')
    ap.add_argument('--after', type=float, default=10.0, help='--screenshot 저장까지 기다릴 초')
    ap.add_argument('--background', choices=[k for k, _ in BACKGROUNDS], default='plan', help='처음 배경')
    args, _ = ap.parse_known_args()

    app = QApplication(sys.argv)
    bridge = RosQtBridge('control_gui')
    win = ControlWindow(bridge, args.background)
    bridge.start()
    app.aboutToQuit.connect(bridge.shutdown)
    win.show()

    if args.screenshot:
        def snap():
            win.grab().save(args.screenshot)
            print('화면 저장:', args.screenshot, flush=True)
            app.quit()
        QTimer.singleShot(int(args.after * 1000), snap)
    sys.exit(app.exec())


if __name__ == '__main__':
    main()
