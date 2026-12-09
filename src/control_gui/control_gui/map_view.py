"""지도 화면: 배경(도면 / 라이다 지도 / Gazebo 사진) 위에 팔레트·Nav2 경로·지게차를 겹쳐 그린다.

좌표: world = map (원점 = UR10e 베이스). 화면은 위쪽 = +y, 오른쪽 = +x.
배경
  plan  : world 파일에서 읽은 구조물을 벡터로 그린 도면 (기본, 확대해도 깔끔)
  map   : Nav2가 실제로 쓰는 라이다 지도 (/map). 위치 추정이 맞는지 볼 때
  photo : Gazebo를 위에서 찍은 사진 (make_topview.py로 미리 만들어 둠)
"""
import math

import numpy as np
from PySide6.QtCore import QPointF, QRectF, Qt, Signal
from PySide6.QtGui import QBrush, QColor, QFont, QImage, QPainter, QPainterPath, QPen, QPixmap, QPolygonF
from PySide6.QtWidgets import QWidget

PALLET_COLORS = {'BLUE': '#1f5fd1', 'YELLOW': '#e0b400', 'RED': '#d62b2b', 'GREEN': '#2e9b3c'}
# 지게차 외곽 (base_link 기준, Nav2 footprint와 같게): 뒤 0.5, 앞 1.1(포크 끝), 폭 0.6
FORKLIFT_FOOTPRINT = [(1.1, 0.3), (1.1, -0.3), (-0.5, -0.3), (-0.5, 0.3)]

# 도면 색: 종류 → (면, 테두리, 글자)
PLAN_STYLE = {
    'wall': ('#8a8f98', '#5a5f66', None),
    'rack': ('#5c85b8', '#2f4f7a', '#ffffff'),
    'pillar': ('#9aa0a6', '#5f6368', None),
    'office': ('#e3d7bf', '#8a7a55', '#4a3f2a'),
    'charger': ('#6cbf7b', '#2e6b3a', '#ffffff'),
    'conveyor': ('#4b4f58', '#202226', '#ffffff'),
    'bin': ('#d05a5a', '#7a1f1f', '#ffffff'),
    'camera': ('#b0b4ba', '#6b6f75', None),
    'outbound': ('#f4effa', '#7b3fa0', '#7b3fa0'),
    'standby': ('#d6efd8', '#2e7d32', '#2e7d32'),
    'walkway': ('#f6e7a2', '#d4b100', '#8a6d00'),
}
# 그리는 순서 (바닥 표시 → 구조물)
PLAN_ORDER = ['walkway', 'outbound', 'standby', 'zone', 'conveyor', 'camera', 'bin', 'office', 'charger',
              'rack', 'pillar', 'wall']


class MapView(QWidget):
    goal_clicked = Signal(float, float)   # 지도를 두 번 누른 곳의 world 좌표

    def __init__(self, zone: dict, shapes, walkers, bounds, photo=None, parent=None):
        super().__init__(parent)
        self.setMinimumSize(640, 560)
        self._zone = zone
        self._shapes = shapes
        self._walkers = walkers
        self._bounds = bounds          # 화면에 보일 world 범위 (방 + 여백)
        self._photo = photo            # (QImage, (x_min, y_min, x_max, y_max)) 또는 None
        self.mode = 'plan'
        self._map = None
        self._map_qimage = None
        self._pose = None
        self._pose_ok = False
        self._path = []
        self._trail = []
        self.show_people = False   # 사람(시뮬레이션 정답 위치) 표시
        self._sim_t = None
        self._static = None        # 배경·팔레트·이름표를 미리 그려 둔 그림 (크기·배경이 바뀔 때만 다시 그림)
        self._static_key = None
        self._map_version = 0
        self._interlock = set()    # 팔이 놓으면 안 되는 팔레트 색 (/forklift/interlock)

    # ---- 데이터 받기 (bridge 시그널에 연결) ----
    def set_mode(self, mode: str):
        self.mode = mode
        self._static = None
        self.update()

    def set_map(self, m):
        self._map = m
        img = np.full(m.image.shape, 128, np.uint8)      # 모름: 회색
        img[m.image == 0] = 250                           # 빈 곳: 흰색
        img[m.image >= 65] = 30                           # 장애물: 검정
        img = np.ascontiguousarray(np.flipud(img))        # 화면 위쪽 = +y
        h, w = img.shape
        self._map_qimage = QImage(img.data, w, h, w, QImage.Format_Grayscale8).copy()
        self._map_version += 1
        self._static = None
        self.update()

    def set_pose(self, x, y, yaw):
        # 다시 그리기를 줄인다 (2026-12-03 측정): WSL은 창 화면을 CPU로 합성해서 바뀐 넓이만큼 비용이 든다.
        # 위치마다 지도 전체를 다시 그리면 시뮬레이션 RTF가 0.79 → 0.65로 떨어짐
        # → 거의 안 움직였으면(AMCL 흔들림) 그리지 않고, 움직이면 지게차 주변만 다시 그린다.
        old, was_ok = self._pose, self._pose_ok
        if was_ok and old is not None and math.hypot(x - old[0], y - old[1]) < 0.005 \
                and abs(math.remainder(yaw - old[2], math.tau)) < 0.005:
            return
        self._pose, self._pose_ok = (x, y, yaw), True
        if not self._trail or math.hypot(x - self._trail[-1][0], y - self._trail[-1][1]) > 0.1:
            self._trail = (self._trail + [(x, y)])[-600:]
        if old is None:
            self.update()
        else:
            self.update(self._robot_rect(old).united(self._robot_rect(self._pose)))

    def set_pose_lost(self, _reason):
        if not self._pose_ok:
            return
        self._pose_ok = False
        self.update() if self._pose is None else self.update(self._robot_rect(self._pose))

    def _robot_rect(self, pose):
        """지게차 몸체·방향선·이름표가 들어가는 화면 사각형 (paintEvent의 '지게차' 부분과 맞출 것)."""
        x, y, _ = pose
        sc = self._scale()
        c = self._px(x, y)
        r = 1.2 * sc + 4                                  # 몸체 끝(포크 1.1 m) + 선 두께
        body = QRectF(c.x() - r, c.y() - r, 2 * r, 2 * r)
        lc = self._px(x + 0.2, y - 0.6)                   # _label 상자: 가운데 기준 180 × 24
        label = QRectF(lc.x() - 92, lc.y() - 14, 184, 28)
        return body.united(label).toAlignedRect()

    def set_sim_time(self, t: float):
        self._sim_t = t
        if self.show_people:
            self.update()

    def set_show_people(self, on: bool):
        self.show_people = bool(on)
        self.update()

    def set_interlock(self, colors):
        colors = set(colors)
        if colors != self._interlock:
            self._interlock = colors
            self.update()

    def reset_run(self):
        """시뮬레이션 다시 시작 때: 이전 실행의 자취·경로·위치 지우기."""
        self._trail, self._path, self._pose = [], [], None
        self.update()

    def set_path(self, pts):
        self._path = pts
        self.update()

    # ---- 좌표 변환 (배경과 상관없이 방 범위를 꽉 차게) ----
    def _transform(self):
        x0, y0, x1, y1 = self._bounds
        s = min((self.width() - 20) / (x1 - x0), (self.height() - 20) / (y1 - y0))
        ox = (self.width() - s * (x1 - x0)) / 2
        oy = (self.height() - s * (y1 - y0)) / 2
        return x0, y1, s, ox, oy

    def _px(self, x, y):
        x0, y1, s, ox, oy = self._transform()
        return QPointF(ox + (x - x0) * s, oy + (y1 - y) * s)

    def _world(self, px, py):
        """화면 좌표 → world 좌표 (_px의 반대)"""
        x0, y1, s, ox, oy = self._transform()
        return x0 + (px - ox) / s, y1 - (py - oy) / s

    def mouseDoubleClickEvent(self, e):
        x, y = self._world(e.position().x(), e.position().y())
        x0, y0, x1, y1 = self._bounds
        if x0 <= x <= x1 and y0 <= y <= y1:
            self.goal_clicked.emit(x, y)

    def _scale(self):
        return self._transform()[2]

    def _poly(self, cx, cy, sx, sy, yaw=0.0):
        c, s = math.cos(yaw), math.sin(yaw)
        return QPolygonF([self._px(cx + c * dx - s * dy, cy + s * dx + c * dy)
                          for dx, dy in [(-sx / 2, -sy / 2), (sx / 2, -sy / 2), (sx / 2, sy / 2), (-sx / 2, sy / 2)]])

    def _image_at(self, p, qimg, x0, y0, x1, y1):
        p.drawImage(QRectF(self._px(x0, y1), self._px(x1, y0)), qimg)

    def _label(self, p, x, y, text, color='#222', size=9, bold=False, bg=False):
        f = QFont(p.font().family(), size)
        f.setBold(bold)
        p.setFont(f)
        c = self._px(x, y)
        box = QRectF(c.x() - 90, c.y() - 12, 180, 24)
        if bg:   # 선과 겹쳐도 읽히게 글자 뒤에 흰 바탕
            r = p.boundingRect(box, Qt.AlignCenter, text).adjusted(-4, -1, 4, 1)
            p.setPen(Qt.NoPen)
            p.setBrush(QColor(255, 255, 255, 215))
            p.drawRoundedRect(r, 3, 3)
        p.setPen(QColor(color))
        p.drawText(box, Qt.AlignCenter, text)

    # ---- 배경: 도면 ----
    def _draw_plan(self, p):
        p.fillRect(self.rect(), QColor('#eceff1'))
        x0, y0, x1, y1 = self._bounds
        p.setPen(Qt.NoPen)
        p.setBrush(QColor('#fbfbf9'))                     # 바닥
        p.drawPolygon(self._poly((x0 + x1) / 2, (y0 + y1) / 2, x1 - x0 - 0.8, y1 - y0 - 0.8))
        # 1 m 격자 (옅게)
        p.setPen(QPen(QColor(0, 0, 0, 18), 1))
        for gx in range(math.ceil(x0), math.floor(x1) + 1):
            p.drawLine(self._px(gx, y0), self._px(gx, y1))
        for gy in range(math.ceil(y0), math.floor(y1) + 1):
            p.drawLine(self._px(x0, gy), self._px(x1, gy))

        order = {k: i for i, k in enumerate(PLAN_ORDER)}
        for sh in sorted(self._shapes, key=lambda s: order.get(s.kind, 99)):
            if sh.kind == 'pedestal':
                continue
            if sh.kind == 'zone':                         # 팔레트 구역 바닥색은 팔레트 겹침 표시로 대신
                continue
            face, edge, _ = PLAN_STYLE.get(sh.kind, ('#ccc', '#888', None))
            p.setPen(QPen(QColor(edge), 1.4))
            brush = QBrush(QColor(face))
            if sh.kind == 'walkway':
                p.setBrush(brush)
                p.drawPolygon(self._poly(sh.cx, sh.cy, sh.sx, sh.sy, sh.yaw))
                p.setBrush(QBrush(QColor(212, 177, 0, 90), Qt.BDiagPattern))
            else:
                p.setBrush(brush)
            p.drawPolygon(self._poly(sh.cx, sh.cy, sh.sx, sh.sy, sh.yaw))

        # 받침대(원)
        for sh in self._shapes:
            if sh.kind == 'pedestal':
                p.setPen(QPen(QColor('#111'), 1.5))
                p.setBrush(QColor('#333'))
                p.drawEllipse(self._px(sh.cx, sh.cy), sh.sx / 2 * self._scale(), sh.sy / 2 * self._scale())

        # 보행자 경로 (점선)
        p.setPen(QPen(QColor(198, 40, 40, 150), 1.6, Qt.DashLine))
        for w in self._walkers:
            p.drawLine(self._px(w.x1, w.y1), self._px(w.x2, w.y2))

        # 이름표
        for sh in self._shapes:
            _, _, txt = PLAN_STYLE.get(sh.kind, (None, None, None))
            if not sh.label or sh.kind in ('walkway', 'standby'):
                continue
            if sh.kind == 'pedestal':
                continue   # 작은 원이라 이름표를 붙이면 팔레트와 겹침
            elif sh.kind == 'charger':   # 상자가 좁아 바깥(오른쪽 위)에 씀
                self._label(p, sh.cx + 0.75, sh.cy + 0.7, sh.label, '#2e6b3a', 9, True, bg=True)
            elif sh.kind == 'conveyor':
                p.save()
                c = self._px(sh.cx, sh.cy)
                p.translate(c)
                p.rotate(90)    # 위→아래로 읽힘, '→'가 상자 흐름 방향(−y)을 가리킴
                f = QFont(p.font().family(), 9)
                f.setBold(True)
                p.setFont(f)
                p.setPen(QColor(txt))
                p.drawText(QRectF(-80, -12, 160, 24), Qt.AlignCenter, '컨베이어 →')
                p.restore()
            else:
                self._label(p, sh.cx, sh.cy, sh.label, txt or '#222', 9, True)
        for sh in self._shapes:
            if sh.kind == 'walkway':
                if sh.sx > sh.sy:   # 가로 통로
                    self._label(p, sh.cx, sh.cy, f'{sh.label} (폭 {min(sh.sx, sh.sy):.1f} m)', '#8a6d00', 9, bg=True)
                else:
                    self._label(p, sh.cx, sh.cy - sh.sy / 2 + 0.6, sh.label, '#8a6d00', 9, True, bg=True)
        sb = self._zone['standby']
        self._label(p, sb['x'], sb['y'] - 0.65, '대기점', '#2e7d32', 9, True)
        self._label(p, self._zone['outbound']['slots'][0]['x'], self._zone['outbound']['slots'][0]['y'] + 0.75,
                    '출고장', '#7b3fa0', 10, True)

    # ---- 그리기 ----
    def _draw_static(self, p):
        """움직이지 않는 것: 배경(도면·지도·사진), 출고장 번호, 팔레트·진입 화살표."""
        p.fillRect(self.rect(), QColor('#e8e8e8'))

        if self.mode == 'plan':
            self._draw_plan(p)
        elif self.mode == 'map':
            if self._map_qimage is not None:
                m = self._map
                h, w = m.image.shape
                self._image_at(p, self._map_qimage, m.origin_x, m.origin_y,
                               m.origin_x + w * m.resolution, m.origin_y + h * m.resolution)
            else:
                self._label(p, -2, 0, '지도 기다리는 중… (/map)', '#555', 12)
        elif self.mode == 'photo':
            if self._photo is not None:
                img, (x0, y0, x1, y1) = self._photo
                self._image_at(p, img, x0, y0, x1, y1)
            else:
                self._label(p, -2, 0.4, 'Gazebo 사진이 없습니다', '#555', 12, True)
                self._label(p, -2, -0.4, 'python3 src/factory_gazebo/scripts/make_topview.py 실행', '#555', 10)

        z = self._zone
        # 출고장 칸 번호
        for i, s in enumerate(z['outbound']['slots'], 1):
            if self.mode != 'plan':
                p.setPen(QPen(QColor('#7b3fa0'), 1.5))
                p.setBrush(Qt.NoBrush)
                p.drawPolygon(self._poly(s['x'], s['y'], 0.6, 0.4, s['yaw']))
            self._label(p, s['x'], s['y'], f'O{i}', '#7b3fa0', 8, True)
        # 팔레트 구역 + 진입 방향 화살표
        for color, pl in z['pallets'].items():
            c, d = pl['center'], pl['pre_dock']
            col = QColor(PALLET_COLORS[color])
            p.setPen(QPen(col.darker(130), 1.5))
            p.setBrush(QColor(col.red(), col.green(), col.blue(), 200 if self.mode == 'plan' else 70))
            p.drawPolygon(self._poly(c['x'], c['y'], 0.6, 0.4, c['yaw']))
            a, b = self._px(d['x'], d['y']), self._px(d['x'] + 0.7 * math.cos(d['yaw']), d['y'] + 0.7 * math.sin(d['yaw']))
            p.setPen(QPen(col, 2.2))
            p.drawLine(a, b)
            ang = math.atan2(b.y() - a.y(), b.x() - a.x())
            for da in (2.6, -2.6):
                p.drawLine(b, QPointF(b.x() + 8 * math.cos(ang + da), b.y() + 8 * math.sin(ang + da)))

    def paintEvent(self, _e):
        key = (self.mode, self.width(), self.height(), self._map_version)
        if self._static is None or self._static_key != key:
            self._static = QPixmap(self.size())
            sp = QPainter(self._static)
            sp.setRenderHint(QPainter.Antialiasing)
            self._draw_static(sp)
            sp.end()
            self._static_key = key
        p = QPainter(self)
        p.drawPixmap(0, 0, self._static)
        p.setRenderHint(QPainter.Antialiasing)

        # Nav2 경로
        if len(self._path) > 1:
            path = QPainterPath(self._px(*self._path[0]))
            for pt in self._path[1:]:
                path.lineTo(self._px(*pt))
            p.setPen(QPen(QColor('#0d8bd9'), 2.5, Qt.DashLine))
            p.setBrush(Qt.NoBrush)
            p.drawPath(path)
        # 지나온 자취
        if len(self._trail) > 1:
            p.setPen(QPen(QColor(255, 120, 0, 150), 1.6))
            for a, b in zip(self._trail, self._trail[1:]):
                p.drawLine(self._px(*a), self._px(*b))

        # 사람: world 파일의 걷는 경로 + 시뮬레이션 시각으로 계산한 '정답 위치' (시뮬레이션에서만 가능)
        if self.show_people and self._sim_t is not None and self._sim_t > 0:
            sc = self._scale()
            for w in self._walkers:
                x, y, yaw = w.pose_at(self._sim_t)
                c = self._px(x, y)
                p.setPen(QPen(QColor('#6a1b9a'), 1.5))
                p.setBrush(QColor(156, 39, 176, 90))                     # 사람 주변 0.5 m
                p.drawEllipse(c, 0.5 * sc, 0.5 * sc)
                p.setBrush(QColor('#8e24aa'))                            # 몸
                p.drawEllipse(c, 0.22 * sc, 0.22 * sc)
                head = self._px(x + 0.12 * math.cos(yaw), y + 0.12 * math.sin(yaw))
                p.setBrush(QColor('#f3d1b5'))                            # 머리 (보는 방향 쪽)
                p.drawEllipse(head, 0.1 * sc, 0.1 * sc)
            if self._walkers:
                x, y, _ = self._walkers[0].pose_at(self._sim_t)
                self._label(p, x + 0.9, y + 0.55, '사람 (시뮬레이션 정답)', '#6a1b9a', 8, True, bg=True)

        # 인터록: 지게차가 작업 중인 통로의 팔레트 → 빨간 굵은 테두리 + '팔 금지'
        for color in self._interlock:
            c = self._zone['pallets'][color]['center']
            p.setPen(QPen(QColor('#d50000'), 3.5))
            p.setBrush(Qt.NoBrush)
            p.drawPolygon(self._poly(c['x'], c['y'], 0.7, 0.5, c['yaw']))
            self._label(p, c['x'], c['y'], '팔 금지', '#d50000', 8, True, bg=True)

        # 지게차
        if self._pose is not None:
            x, y, yaw = self._pose
            c, s = math.cos(yaw), math.sin(yaw)
            body = QPolygonF([self._px(x + c * dx - s * dy, y + s * dx + c * dy) for dx, dy in FORKLIFT_FOOTPRINT])
            col = QColor('#ff6d00') if self._pose_ok else QColor('#9e9e9e')
            p.setPen(QPen(col.darker(150), 2))
            p.setBrush(QBrush(QColor(col.red(), col.green(), col.blue(), 170)))
            p.drawPolygon(body)
            p.setPen(QPen(QColor('#000'), 2))
            p.drawLine(self._px(x, y), self._px(x + 0.8 * c, y + 0.8 * s))
            self._label(p, x + 0.2, y - 0.6, f'지게차 ({x:.1f}, {y:.1f})', '#000', 9, True)
        p.end()
