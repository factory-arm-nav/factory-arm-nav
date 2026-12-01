"""Gazebo 위에서 본 사진을 한 장 찍어 관제 GUI의 'Gazebo 사진' 배경으로 쓸 수 있게 저장한다.

- 사람은 빼고 찍는다(멈춘 사람이 배경에 남지 않게).
- 카메라가 바닥을 수직으로 내려다보므로 바닥 위치는 사진 픽셀과 world 좌표가 직선 관계다.
  카메라 높이와 시야각으로 사진이 덮는 world 범위를 계산해 함께 저장한다.
  (랙처럼 높은 물체의 윗면은 원근 때문에 바깥쪽으로 조금 벌어져 보인다.)
- 저장 위치: ~/.cache/factory_amr_nav/topview.png + topview.yaml (사진이라 저장소에는 올리지 않음)

사용 (다른 Gazebo가 떠 있지 않을 때, 빌드·source 후)
  source .venv/bin/activate
  python3 src/factory_gazebo/scripts/make_topview.py
"""
import math
import os
import subprocess
import sys
import tempfile
import time

import numpy as np
import yaml
from factory_gui_common.layout import world_sdf_text
from gz.msgs10.image_pb2 import Image
from gz.transport13 import Node

CAM_X, CAM_Y, CAM_H = -2.0, 0.0, 21.0   # 방 가운데 위 21 m
HFOV = 0.9                              # 수평 시야각 [rad] → 사진 가로가 y 방향 약 20 m
W, H = 1000, 880                        # 사진 크기 [px] (회전 전)
OUT_DIR = os.path.expanduser('~/.cache/factory_amr_nav')


def gazebo_running() -> bool:
    """실제로 'gz sim'을 실행 중인 프로세스가 있는지 (pgrep -f는 명령 글자만 들어 있어도 잡혀서 쓰지 않음)."""
    for pid in filter(str.isdigit, os.listdir('/proc')):
        try:
            with open(f'/proc/{pid}/cmdline', 'rb') as f:
                args = f.read().split(b'\0')
        except OSError:
            continue
        # gz는 ruby 스크립트라 [ruby, .../gz, sim, ...] 또는 [gz, sim, ...] 형태
        for i, a in enumerate(args[:-1]):
            if os.path.basename(a) == b'gz' and args[i + 1] == b'sim':
                return True
    return False


def main():
    if gazebo_running():
        print('다른 Gazebo가 실행 중입니다. 메시지가 섞이므로 끄고 다시 실행하세요.')
        return 1

    cam = f'''<model name="topview_cam"><static>true</static><pose>{CAM_X} {CAM_Y} {CAM_H} 0 1.5708 0</pose>
  <link name="l"><sensor name="top" type="camera"><topic>/topview_cam</topic><update_rate>2</update_rate>
  <camera><horizontal_fov>{HFOV}</horizontal_fov><image><width>{W}</width><height>{H}</height><format>R8G8B8</format></image>
  <clip><near>1</near><far>40</far></clip></camera></sensor></link></model>
</world>'''
    sdf = world_sdf_text(with_person=False).replace('</world>', cam)
    world_file = tempfile.NamedTemporaryFile('w', suffix='.sdf', delete=False)
    world_file.write(sdf)
    world_file.close()

    gz = subprocess.Popen(['gz', 'sim', '-s', '-r', '--headless-rendering', world_file.name],
                          stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    try:
        got = {}
        node = Node()
        node.subscribe(Image, '/topview_cam', lambda m: got.__setitem__('img', m))
        t0 = time.time()
        while 'img' not in got and time.time() - t0 < 90:
            time.sleep(0.2)
        if 'img' not in got:
            print('90초 안에 사진을 못 받았습니다.')
            return 1
        time.sleep(1.0)   # 첫 장은 조명이 덜 잡힐 수 있어 한 장 더 기다림
        m = got['img']
        img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
    finally:
        os.killpg(gz.pid, 15)
        gz.wait(timeout=10)
        os.remove(world_file.name)

    # 카메라 사진은 위쪽 = +x, 왼쪽 = +y → 시계 방향 90° 돌려 위쪽 = +y, 오른쪽 = +x 로 맞춤
    img = np.ascontiguousarray(np.rot90(img, k=-1))
    half_y = CAM_H * math.tan(HFOV / 2)          # 회전 전 가로(= y 방향) 반폭
    half_x = half_y * H / W                       # 회전 전 세로(= x 방향) 반폭
    bounds = {'x_min': CAM_X - half_x, 'x_max': CAM_X + half_x,
              'y_min': CAM_Y - half_y, 'y_max': CAM_Y + half_y}

    os.makedirs(OUT_DIR, exist_ok=True)
    import cv2
    cv2.imwrite(os.path.join(OUT_DIR, 'topview.png'), cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
    with open(os.path.join(OUT_DIR, 'topview.yaml'), 'w') as f:
        yaml.safe_dump({'image': 'topview.png', 'bounds': {k: round(v, 4) for k, v in bounds.items()},
                        'note': '위쪽 = +y, 오른쪽 = +x. 바닥(z = 0) 기준 좌표'}, f, sort_keys=False, allow_unicode=True)
    print(f"저장: {OUT_DIR}/topview.png ({img.shape[1]} × {img.shape[0]} px), "
          f"범위 x {bounds['x_min']:.2f} ~ {bounds['x_max']:.2f}, y {bounds['y_min']:.2f} ~ {bounds['y_max']:.2f}")
    return 0


if __name__ == '__main__':
    sys.exit(main())
