"""출고장에 상자를 실은 팔레트 4개를 놓고, 사진마다 칸을 채우거나 비운다.

왜: 출고장이 빈 사진으로만 배운 모델이 반출된 팔레트를 '쓰러진 사람'으로 봄 (2026-12-11, 반출 4번에 헛경보 33번 중 대부분).
사진용 모형이라 고정(static)이고 지게차 미션과는 상관없다. 시뮬레이션을 끄면 사라진다.
"""
import os
import re
import subprocess

import yaml

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), *['..'] * 4))
PKG = os.path.join(ROOT, 'src', 'factory_gazebo')
BOX = (0.20, 0.13, 0.12)                                         # 분류 상자 크기 [m]
COLORS = ('0.80 0.10 0.10', '0.12 0.25 0.85', '0.10 0.60 0.22', '0.90 0.82 0.05')
SPOTS = [(-0.15, -0.09), (0.12, 0.09), (-0.15, 0.09), (0.12, -0.09)]


def gz(service, kind, req):
    for _ in range(3):
        r = subprocess.run(['gz', 'service', '-s', f'/world/factory/{service}', '--reqtype', kind, '--reptype', 'gz.msgs.Boolean',
                            '--timeout', '3000', '--req', req], capture_output=True, text=True, timeout=15)
        if 'true' in r.stdout:
            return True
    return False


class OutboundPallets:
    def __init__(self, rng):
        with open(os.path.join(PKG, 'config', 'zone_poses.yaml')) as f:
            self.slots = [(s['x'], s['y']) for s in yaml.safe_load(f)['outbound']['slots']]
        with open(os.path.join(PKG, 'models', 'quarter_pallet', 'model.sdf')) as f:
            pallet = f.read()
        self.rng, self.used = rng, []
        for i, n in enumerate((1, 1, 2, 4)):                     # 상자 수를 다르게
            boxes = ''.join(
                f'<visual name="box_{k}"><pose>{x} {y} {0.15 + BOX[2] / 2} 0 0 0</pose><geometry><box><size>{BOX[0]} {BOX[1]} {BOX[2]}</size></box>'
                f'</geometry><material><diffuse>{COLORS[i]} 1</diffuse><ambient>{COLORS[i]} 1</ambient></material></visual>'
                for k, (x, y) in enumerate(SPOTS[:n]))
            sdf = re.sub(r'<model name="[^"]*">', f'<model name="photo_pallet_{i}"><static>true</static>', pallet, count=1)
            sdf = sdf.replace('</link>', boxes + '</link>', 1)
            path = f'/tmp/photo_pallet_{i}.sdf'
            with open(path, 'w') as f:
                f.write(sdf)
            if not gz('create', 'gz.msgs.EntityFactory', f'sdf_filename: "{path}" name: "photo_pallet_{i}" pose {{position {{x: {i} z: -5}}}}'):
                raise RuntimeError('팔레트 모형을 못 만듦')

    def shuffle(self):
        """칸마다 70 % 확률로 무작위 팔레트를 놓는다. 채운 칸의 (x, y)는 self.used."""
        order = self.rng.sample(range(4), 4)
        self.used = []
        for i, (x, y) in zip(order, self.slots):
            on = self.rng.random() < 0.7
            if on:
                self.used.append((x, y))
            px, py = x + self.rng.gauss(0, 0.01), y + self.rng.gauss(0, 0.01)
            gz('set_pose', 'gz.msgs.Pose', f'name: "photo_pallet_{i}" position {{x: {px} y: {py} z: {0 if on else -5}}} orientation {{w: 1}}')
