"""공장 도면 그리기: world 파일(xacro → SDF)과 zone_poses.yaml을 읽어 평면도 PNG를 만든다.

world를 바꾸면 이 스크립트만 다시 돌리면 도면이 갱신된다(좌표를 손으로 옮겨 적지 않음).

사용 (워크스페이스 루트에서, 빌드·source 후)
  python3 src/factory_gazebo/scripts/draw_layout.py            # → docs/images/factory_layout.png
  python3 src/factory_gazebo/scripts/draw_layout.py out.png
"""
import math
import os
import subprocess
import sys
import xml.etree.ElementTree as ET

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib import font_manager  # noqa: E402
from matplotlib.patches import FancyArrowPatch, Polygon, Rectangle  # noqa: E402
import yaml  # noqa: E402
from ament_index_python.packages import get_package_share_directory  # noqa: E402

# 한글 글꼴 (없으면 기본 글꼴)
for name in ('NanumGothic', 'NanumBarunGothic', 'Noto Sans CJK KR'):
    if any(name in f.name for f in font_manager.fontManager.ttflist):
        plt.rcParams['font.family'] = name
        break
plt.rcParams['axes.unicode_minus'] = False

SHARE = get_package_share_directory('factory_gazebo')
WS_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
OUT = sys.argv[1] if len(sys.argv) > 1 else os.path.join(WS_ROOT, 'docs', 'images', 'factory_layout.png')

# 이름 앞부분 → (표시 이름, 면 색, 테두리 색)
STYLE = {
    'wall_': ('벽', '#9e9e9e', '#616161'),
    'rack_': ('랙', '#5c85b8', '#2f4f7a'),
    'pillar_': ('기둥', '#8d8d8d', '#424242'),
    'site_office': ('현장 사무실', '#d8cbb0', '#8a7a55'),
    'charging_station': ('충전소', '#5fae6e', '#2e6b3a'),
    'conveyor_placeholder': ('컨베이어', '#55555c', '#222'),
    'reject_bin_placeholder': ('불량함', '#c94a4a', '#7a1f1f'),
    'camera_pole': ('카메라 기둥', '#777', '#333'),
    'camera_boom': ('', '#777', '#333'),
    'outbound_': ('', '#eeeeee', '#7b3fa0'),
    'standby_mark': ('', '#bfe3c0', '#2e7d32'),
    'walkway_': ('', '#f3e08a', '#c9a800'),
    'crosswalk': ('', '#f3e08a', '#c9a800'),
}
PALLET_COLORS = {'BLUE': '#1f5fd1', 'YELLOW': '#e0b400', 'RED': '#d62b2b', 'GREEN': '#2e9b3c'}
PALLET_KR = {'BLUE': '파랑', 'YELLOW': '노랑', 'RED': '빨강', 'GREEN': '초록'}


def world_sdf():
    xacro_file = os.path.join(SHARE, 'worlds', 'factory.sdf.xacro')
    env = dict(os.environ, FACTORY_WITH_PERSON='true')
    return subprocess.run(['xacro', xacro_file], capture_output=True, text=True, env=env, check=True).stdout


def nums(text):
    return [float(v) for v in text.split()]


def style_of(name):
    for k, v in STYLE.items():
        if name.startswith(k):
            return v
    return None


def rect(ax, cx, cy, sx, sy, yaw, face, edge, lw=1.2, z=2, alpha=1.0, hatch=None):
    c, s = math.cos(yaw), math.sin(yaw)
    pts = [(cx + c * dx - s * dy, cy + s * dx + c * dy)
           for dx, dy in [(-sx / 2, -sy / 2), (sx / 2, -sy / 2), (sx / 2, sy / 2), (-sx / 2, sy / 2)]]
    ax.add_patch(Polygon(pts, closed=True, facecolor=face, edgecolor=edge, lw=lw, zorder=z, alpha=alpha, hatch=hatch))


def main():
    root = ET.fromstring(world_sdf())
    world = root.find('world')
    with open(os.path.join(SHARE, 'config', 'zone_poses.yaml')) as f:
        zone = yaml.safe_load(f)

    fig, ax = plt.subplots(figsize=(16, 14.5), dpi=110)
    ax.set_facecolor('#fafafa')

    labeled = set()
    # 1) 고정 상자·바닥 표시 (world 파일에서 읽음)
    for m in world.findall('model'):
        name = m.get('name')
        st = style_of(name)
        if st is None:
            continue
        pose = nums(m.findtext('pose', '0 0 0 0 0 0'))
        box = m.find('.//visual/geometry/box/size')
        if box is None:
            continue
        sx, sy, _ = nums(box.text)
        label, face, edge = st
        floor = name.startswith(('outbound_', 'standby_mark', 'walkway_', 'crosswalk'))
        rect(ax, pose[0], pose[1], sx, sy, pose[5], face, edge, lw=1.0 if floor else 1.4,
             z=1 if floor else 3, alpha=0.9 if floor else 1.0, hatch='//' if name.startswith(('walkway_', 'crosswalk')) else None)
        if label and label not in labeled and not name.startswith('wall_'):
            labeled.add(label) if label in ('랙', '기둥') else None
            ax.text(pose[0], pose[1], label, ha='center', va='center', fontsize=10, zorder=6,
                    color='white' if face in ('#5c85b8', '#55555c', '#c94a4a', '#5fae6e') else '#222')

    # 받침대(원통)
    for m in world.findall('model'):
        if m.get('name') == 'arm_pedestal':
            p = nums(m.findtext('pose'))
            ax.add_patch(plt.Circle((p[0], p[1]), 0.15, color='#333', zorder=4))
            ax.annotate('UR10e 받침대\n(원점 0, 0)', (p[0], p[1]), xytext=(p[0] + 1.3, p[1] - 0.55), fontsize=9,
                        arrowprops=dict(arrowstyle='->', color='#333'), zorder=7)

    # 2) 팔레트·진입 직전 위치 (zone_poses)
    for color, p in zone['pallets'].items():
        c = p['center']
        rect(ax, c['x'], c['y'], 0.6, 0.4, c['yaw'], PALLET_COLORS[color], '#222', lw=1.2, z=4)
        d = p['pre_dock']
        ax.add_patch(FancyArrowPatch((d['x'], d['y']), (d['x'] + 0.9 * math.cos(d['yaw']), d['y'] + 0.9 * math.sin(d['yaw'])),
                                     arrowstyle='-|>', mutation_scale=18, color=PALLET_COLORS[color], lw=2.2, zorder=5))
        ax.plot(d['x'], d['y'], 'o', color=PALLET_COLORS[color], ms=6, zorder=5)
        off = {'BLUE': (0.35, 0.25), 'YELLOW': (0.35, -0.35), 'RED': (-0.15, 0.35), 'GREEN': (-0.15, -0.5)}[color]
        ax.text(d['x'] + off[0], d['y'] + off[1], f"{PALLET_KR[color]} 진입\n({d['x']:g}, {d['y']:g})",
                fontsize=8.5, color=PALLET_COLORS[color], zorder=6)

    # 3) 출고장·대기점 글자
    for i, s in enumerate(zone['outbound']['slots'], 1):
        ax.text(s['x'], s['y'], f'O{i}', ha='center', va='center', fontsize=9, color='#7b3fa0', zorder=6)
    ax.text(-8.3, 2.25, f"출고장 4칸 (x {zone['outbound']['slots'][0]['x']:g})", ha='center', fontsize=10, color='#7b3fa0')
    sb = zone['standby']
    ax.add_patch(FancyArrowPatch((sb['x'], sb['y']), (sb['x'] + 0.8, sb['y']), arrowstyle='-|>', mutation_scale=16,
                                 color='#2e7d32', lw=2, zorder=5))
    ax.text(sb['x'], sb['y'] - 0.75, f"지게차 대기점 ({sb['x']:g}, {sb['y']:g})", ha='center', fontsize=9.5, color='#2e7d32')

    # 4) 보행자 경로 (actor 궤적)
    for a in world.findall('actor'):
        wps = [nums(w.findtext('pose')) for w in a.findall('.//waypoint')]
        (x1, y1), (x2, y2) = wps[0][:2], wps[1][:2]
        ax.annotate('', (x2, y2), (x1, y1), arrowprops=dict(arrowstyle='<|-|>', color='#c62828', lw=1.6, ls='--'), zorder=6)
        ax.plot([x1], [y1], marker='$☺$', ms=16, color='#c62828', zorder=7)
    ax.text(-4.5, -4.95, '횡단보도', ha='center', fontsize=10, color='#8a6d00', zorder=6)
    ax.text(-8.9, 5.2, '북쪽 보행자 통로 (폭 1.2 m)', va='center', fontsize=10, color='#8a6d00', zorder=6)
    ax.text(-8.9, -5.2, '남쪽 보행자 통로 (폭 1.2 m)', va='center', fontsize=10, color='#8a6d00', zorder=6)

    # 5) 치수·축
    ax.annotate('', (6, -7.7), (-10, -7.7), arrowprops=dict(arrowstyle='<->', color='#444'))
    ax.text(-2, -7.95, '16 m  (x −10 ~ +6)', ha='center', va='top', fontsize=11)
    ax.annotate('', (6.7, 7), (6.7, -7), arrowprops=dict(arrowstyle='<->', color='#444'))
    ax.text(6.85, 0, '14 m\n(y −7 ~ +7)', va='center', fontsize=11)
    ax.axhline(0, color='#2e7d32', lw=0.8, ls=':', zorder=0)
    ax.axvline(0, color='#2e7d32', lw=0.8, ls=':', zorder=0)
    ax.set_xlim(-10.8, 8.0)
    ax.set_ylim(-8.6, 7.8)
    ax.set_aspect('equal')
    ax.set_xticks(range(-10, 7))
    ax.set_yticks(range(-7, 8))
    ax.grid(color='#dddddd', lw=0.6, zorder=0)
    ax.set_xlabel('x [m]  (world = map, 원점 = UR10e 베이스)')
    ax.set_ylabel('y [m]')
    ax.set_title('공장 도면 — 분류 셀(성민) + 창고·지게차(지게차 담당)\n'
                 '화살표 = 지게차 진입 방향 · 점선 화살표 = 보행자 왕복 경로 · 빗금 = 보행자 통로', fontsize=14)

    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    fig.tight_layout()
    fig.savefig(OUT)
    print('저장:', OUT)


if __name__ == '__main__':
    main()
