"""지도 화면: 지도 이미지 위에 구역 표시·Nav2 경로·지게차를 겹쳐 그린다.

좌표: world = map (원점 = UR10e 베이스). 화면은 위쪽 = +y, 오른쪽 = +x.
"""
import math

import numpy as np
from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import QBrush, QColor, QFont, QImage, QPainter, QPainterPath, QPen, QPolygonF
from PySide6.QtWidgets import QWidget

PALLET_COLORS = {'BLUE': '#1f5fd1', 'YELLOW': '#e0b400', 'RED': '#d62b2b', 'GREEN': '#2e9b3c'}
# 지게차 외곽 (base_link 기준, Nav2 footprint와 같게): 뒤 0.5, 앞 1.1(포크 끝), 폭 0.6
FORKLIFT_FOOTPRINT = [(1.1, 0.3), (1.1, -0.3), (-0.5, -0.3), (-0.5, 0.3)]


class MapView(QWidget):
    def __init__(self, zone: dict, parent=None):
        super().__init__(parent)
        self.setMinimumSize(640, 560)
        self._zone = zone
        self._map = None          # MapData
        self._qimage = None
        self._pose = None         # (x, y, yaw)
        self._pose_ok = False
        self._path = []
        self._trail = []          # 지나온 자취

    # ---- 데이터 받기 (bridge 시그널에 연결) ----
    def set_map(self, m):
        self._map = m
        img = np.full(m.image.shape, 128, np.uint8)      # 모름: 회색
        img[m.image == 0] = 250                           # 빈 곳: 흰색
        img[m.image >= 65] = 30                           # 장애물: 검정
        img = np.ascontiguousarray(np.flipud(img))        # 화면 위쪽 = +y
        h, w = img.shape
        self._qimage = QImage(img.data, w, h, w, QImage.Format_Grayscale8).copy()
        self.update()

    def set_pose(self, x, y, yaw):
        self._pose, self._pose_ok = (x, y, yaw), True
        if not self._trail or math.hypot(x - self._trail[-1][0], y - self._trail[-1][1]) > 0.1:
            self._trail = (self._trail + [(x, y)])[-600:]
        self.update()

    def set_pose_lost(self, _reason):
        self._pose_ok = False
        self.update()

    def set_path(self, pts):
        self._path = pts
        self.update()

    # ---- 좌표 변환 ----
    def _world_bounds(self):
        if self._map is not None:
            h, w = self._map.image.shape
            return (self._map.origin_x, self._map.origin_y,
                    self._map.origin_x + w * self._map.resolution, self._map.origin_y + h * self._map.resolution)
        return (-10.5, -7.5, 6.5, 7.5)   # 지도 받기 전: 방 크기로

    def _transform(self):
        x0, y0, x1, y1 = self._world_bounds()
        margin = 10
        s = min((self.width() - 2 * margin) / (x1 - x0), (self.height() - 2 * margin) / (y1 - y0))
        ox = (self.width() - s * (x1 - x0)) / 2
        oy = (self.height() - s * (y1 - y0)) / 2
        return x0, y1, s, ox, oy

    def _px(self, x, y):
        x0, y1, s, ox, oy = self._transform()
        return QPointF(ox + (x - x0) * s, oy + (y1 - y) * s)

    def _poly(self, cx, cy, sx, sy, yaw=0.0):
        c, s = math.cos(yaw), math.sin(yaw)
        return QPolygonF([self._px(cx + c * dx - s * dy, cy + s * dx + c * dy)
                          for dx, dy in [(-sx / 2, -sy / 2), (sx / 2, -sy / 2), (sx / 2, sy / 2), (-sx / 2, sy / 2)]])

    # ---- 그리기 ----
    def paintEvent(self, _e):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor('#e8e8e8'))

        if self._qimage is not None:
            x0, y0, x1, y1 = self._world_bounds()
            p.drawImage(QRectF(self._px(x0, y1), self._px(x1, y0)), self._qimage)
        else:
            p.setPen(QColor('#555'))
            p.drawText(self.rect(), Qt.AlignCenter, '지도 기다리는 중… (/map)')

        z = self._zone
        # 보행자 통로 (반투명 노랑)
        p.setPen(Qt.NoPen)
        p.setBrush(QColor(240, 210, 60, 70))
        for wk in z.get('walkways', {}).values():
            p.drawPolygon(self._poly((wk['x_min'] + wk['x_max']) / 2, (wk['y_min'] + wk['y_max']) / 2,
                                     wk['x_max'] - wk['x_min'], wk['y_max'] - wk['y_min']))
        # 출고장 칸
        p.setPen(QPen(QColor('#7b3fa0'), 1.5))
        p.setBrush(Qt.NoBrush)
        for i, s in enumerate(z['outbound']['slots'], 1):
            p.drawPolygon(self._poly(s['x'], s['y'], 0.6, 0.4, s['yaw']))
            p.drawText(self._px(s['x'] - 0.15, s['y'] + 0.3), f'O{i}')
        # 팔레트 구역
        for color, pl in z['pallets'].items():
            c = pl['center']
            p.setPen(QPen(QColor(PALLET_COLORS[color]), 2.5))
            p.drawPolygon(self._poly(c['x'], c['y'], 0.6, 0.4, c['yaw']))
        # 대기점
        sb = z['standby']
        p.setPen(QPen(QColor('#2e7d32'), 2))
        p.drawEllipse(self._px(sb['x'], sb['y']), 6, 6)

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
            p.setPen(QPen(QColor(255, 120, 0, 140), 1.5))
            for a, b in zip(self._trail, self._trail[1:]):
                p.drawLine(self._px(*a), self._px(*b))

        # 지게차
        if self._pose is not None:
            x, y, yaw = self._pose
            c, s = math.cos(yaw), math.sin(yaw)
            body = QPolygonF([self._px(x + c * dx - s * dy, y + s * dx + c * dy) for dx, dy in FORKLIFT_FOOTPRINT])
            col = QColor('#ff6d00') if self._pose_ok else QColor('#9e9e9e')
            p.setPen(QPen(col.darker(150), 2))
            p.setBrush(QBrush(QColor(col.red(), col.green(), col.blue(), 150)))
            p.drawPolygon(body)
            p.setPen(QPen(QColor('#000'), 2))
            p.drawLine(self._px(x, y), self._px(x + 0.8 * c, y + 0.8 * s))
            p.setFont(QFont(p.font().family(), 9, QFont.Bold))
            p.drawText(self._px(x + 0.3, y - 0.45), f'지게차 ({x:.2f}, {y:.2f})')
        p.end()
