"""공장 도면 데이터: world 파일(xacro → SDF)을 읽어 구조물의 위치·크기·이름을 돌려준다.

관제 GUI·업무 화면의 '도면' 배경과 도면 그림 스크립트가 같이 쓴다.
world를 바꾸면 도면도 자동으로 바뀐다(좌표를 손으로 옮겨 적지 않음).
"""
import os
import subprocess
import xml.etree.ElementTree as ET
from dataclasses import dataclass

from ament_index_python.packages import get_package_share_directory

# world 모델 이름 앞부분 → (종류, 표시 이름). 위에서부터 먼저 맞는 것을 씀
KINDS = [
    ('wall_', 'wall', ''),
    ('rack_', 'rack', '랙'),
    ('pillar_', 'pillar', ''),
    ('site_office', 'office', '현장 사무실'),
    ('charging_station', 'charger', '충전소'),
    ('conveyor', 'conveyor', '컨베이어'),
    ('reject_bin', 'bin', '불량함'),
    ('camera_pole', 'camera', ''),
    ('camera_boom', 'camera', ''),
    ('outbound_', 'outbound', ''),
    ('standby_mark', 'standby', '대기점'),
    ('walkway_', 'walkway', '보행자 통로'),
    ('crosswalk', 'walkway', '횡단보도'),
    ('zone_', 'zone', ''),
]


@dataclass
class Shape:
    name: str      # world 모델 이름
    kind: str      # wall / rack / pillar / office / charger / conveyor / bin / camera / outbound / standby / walkway / zone / pedestal
    label: str     # 화면에 쓸 이름 (없으면 '')
    cx: float
    cy: float
    sx: float      # 크기 (원통이면 지름)
    sy: float
    yaw: float
    height: float = 0.0


@dataclass
class WalkerRoute:
    name: str
    x1: float
    y1: float
    x2: float
    y2: float
    waypoints: list = None   # [(시각 s, x, y, 방향 rad), ...] world 파일의 trajectory 그대로
    loop: bool = True

    def pose_at(self, t: float):
        """시뮬레이션 시각 t에서 사람 위치 (x, y, 방향). actor는 시각 0에 출발해 경로를 반복한다."""
        wps = self.waypoints
        if not wps:
            return self.x1, self.y1, 0.0
        period = wps[-1][0]
        if self.loop and period > 0:
            t = t % period
        t = max(wps[0][0], min(t, wps[-1][0]))
        for (t0, x0, y0, a0), (t1, x1, y1, a1) in zip(wps, wps[1:]):
            if t0 <= t <= t1:
                r = 0.0 if t1 == t0 else (t - t0) / (t1 - t0)
                return x0 + (x1 - x0) * r, y0 + (y1 - y0) * r, a1 if r > 0.5 else a0
        return wps[-1][1], wps[-1][2], wps[-1][3]


def _nums(text):
    return [float(v) for v in text.split()]


def world_sdf_text(with_person: bool = True) -> str:
    xacro_file = os.path.join(get_package_share_directory('factory_gazebo'), 'worlds', 'factory.sdf.xacro')
    env = dict(os.environ, FACTORY_WITH_PERSON='true' if with_person else 'false')
    return subprocess.run(['xacro', xacro_file], capture_output=True, text=True, env=env, check=True).stdout


def load_layout():
    """(구조물 목록, 보행자 경로 목록)을 돌려준다."""
    world = ET.fromstring(world_sdf_text(with_person=True)).find('world')
    shapes, walkers = [], []
    for m in world.findall('model'):
        name = m.get('name')
        pose = _nums(m.findtext('pose', '0 0 0 0 0 0'))
        if name == 'arm_pedestal':
            r = float(m.findtext('.//visual/geometry/cylinder/radius'))
            shapes.append(Shape(name, 'pedestal', 'UR10e', pose[0], pose[1], 2 * r, 2 * r, 0.0, 0.5))
            continue
        kind = next(((k, lbl) for prefix, k, lbl in KINDS if name.startswith(prefix)), None)
        box = m.find('.//visual/geometry/box/size')
        if kind is None or box is None:
            continue
        sx, sy, sz = _nums(box.text)
        shapes.append(Shape(name, kind[0], kind[1], pose[0], pose[1], sx, sy, pose[5], sz))
    for a in world.findall('actor'):
        wps = [(float(w.findtext('time')), *_nums(w.findtext('pose'))) for w in a.findall('.//waypoint')]
        if len(wps) >= 2:
            loop = (a.findtext('.//script/loop', 'true').strip().lower() == 'true')
            walkers.append(WalkerRoute(a.get('name'), wps[0][1], wps[0][2], wps[1][1], wps[1][2],
                                       [(w[0], w[1], w[2], w[6]) for w in wps], loop))
    return shapes, walkers


# 방 범위: 벽 바깥쪽 끝 (도면·사진 배경의 화면 범위로 씀)
def room_bounds(shapes, margin=0.4):
    walls = [s for s in shapes if s.kind == 'wall'] or shapes
    x0 = min(s.cx - s.sx / 2 for s in walls) - margin
    x1 = max(s.cx + s.sx / 2 for s in walls) + margin
    y0 = min(s.cy - s.sy / 2 for s in walls) - margin
    y1 = max(s.cy + s.sy / 2 for s in walls) + margin
    return x0, y0, x1, y1
