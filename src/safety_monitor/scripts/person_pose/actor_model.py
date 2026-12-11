"""Gazebo 사람(actor)의 뼈대를 직접 계산한다: 작업자 + 동작 이름 + 시각 → 사람 기준 관절 17개(COCO 순서)와 몸 겉면 점.

사진에 손으로 관절을 찍는 대신 이 값을 카메라로 투영해 정답 라벨로 쓴다 (make_dataset.py).
사람 기준 좌표: 원점 = actor 위치(엉덩이), x = 앞(얼굴 방향), y = 왼쪽, z = 위.
"""
import json
import os
import re
import tempfile
import xml.etree.ElementTree as ET

import numpy as np

COCO = ['코', '왼눈', '오른눈', '왼귀', '오른귀', '왼어깨', '오른어깨', '왼팔꿈치', '오른팔꿈치', '왼손목', '오른손목',
        '왼엉덩이', '오른엉덩이', '왼무릎', '오른무릎', '왼발목', '오른발목']
BONES = {5: 'LeftArm', 6: 'RightArm', 7: 'LeftForeArm', 8: 'RightForeArm', 9: 'LeftHand', 10: 'RightHand',
         11: 'LeftUpLeg', 12: 'RightUpLeg', 13: 'LeftLeg', 14: 'RightLeg', 15: 'LeftFoot', 16: 'RightFoot'}


MODELS = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), *['..'] * 3, 'factory_gazebo', 'models'))


def _floats(e):
    return np.array(e.text.split(), float)


class Actor:
    def __init__(self, worker, name):
        root = ET.parse(os.path.join(MODELS, worker, f'{name}.dae')).getroot()
        self.ns = root.tag.split('}')[0] + '}'
        q = lambda t: self.ns + t                                    # noqa: E731
        ids = {e.get('id'): e for e in root.iter() if e.get('id')}
        src = lambda i: _floats(ids[i.lstrip('#')].find(q('float_array')))     # noqa: E731
        # 뼈 계층
        self.parent, self.rest, self.order = {}, {}, []

        def walk(node, parent):
            for c in node.findall(q('node')):
                if c.get('type') == 'JOINT':
                    n = c.get('sid')
                    self.parent[n], self.rest[n] = parent, _floats(c.find(q('matrix'))).reshape(4, 4)
                    self.order.append(n)
                    walk(c, n)
                else:
                    walk(c, parent)
        for vs in root.iter(q('visual_scene')):
            walk(vs, None)
        # 동작: 뼈마다 시각별 4×4
        self.times, self.keys = None, {}
        for ch in root.iter(q('channel')):
            smp = ids[ch.get('source').lstrip('#')]
            inp = {i.get('semantic'): i.get('source') for i in smp.findall(q('input'))}
            self.times = src(inp['INPUT'])
            self.keys[ch.get('target').split('/')[0]] = src(inp['OUTPUT']).reshape(-1, 4, 4)
        self.length = float(self.times[-1])
        with open(os.path.join(MODELS, worker, 'worker.json')) as f:
            self.info = json.load(f)
        self.face, self.hip = np.array(self.info['face']), self.info['hip'][name]      # 처음 자세의 얼굴 점, 서 있을 때 엉덩이 높이
        # 겉면: 꼭짓점과 뼈 가중치
        ctrl = next(root.iter(q('controller')))
        skin = ctrl.find(q('skin'))
        geo = ids[skin.get('source').lstrip('#')]
        pos = next(i for i in geo.iter(q('input')) if i.get('semantic') == 'POSITION').get('source')
        v = src(pos).reshape(-1, 3)
        bsm = _floats(skin.find(q('bind_shape_matrix'))).reshape(4, 4)
        self.verts = (bsm @ np.c_[v, np.ones(len(v))].T).T
        jn = {i.get('semantic'): i.get('source') for i in skin.find(q('joints')).findall(q('input'))}
        e = ids[jn['JOINT'].lstrip('#')]
        arr = e.find(q('Name_array'))
        self.jnames = (arr if arr is not None else e.find(q('IDREF_array'))).text.split()
        self.inv = src(jn['INV_BIND_MATRIX']).reshape(-1, 4, 4)
        vw = skin.find(q('vertex_weights'))
        wsrc = src(next(i for i in vw.findall(q('input')) if i.get('semantic') == 'WEIGHT').get('source'))
        cnt, idx = _floats(vw.find(q('vcount'))).astype(int), _floats(vw.find(q('v'))).astype(int).reshape(-1, 2)
        self.W = np.zeros((len(v), len(self.jnames)))
        vi = np.repeat(np.arange(len(v)), cnt)
        np.add.at(self.W, (vi, idx[:, 0]), wsrc[idx[:, 1]])
        self.skin = self if name == 'walk' else base_of(worker)
        self.v_by_joint = [np.nonzero(self.W[:, j] > 1e-4)[0] for j in range(len(self.jnames))]

    def bones(self, t):
        """시각 t의 뼈 변환 {이름: 4×4} (두 시각 사이는 행렬을 섞어 씀: 30 Hz라 차이가 작음)."""
        t = t % self.length
        i = int(np.clip(np.searchsorted(self.times, t) - 1, 0, len(self.times) - 2))
        a = float(np.clip((t - self.times[i]) / (self.times[i + 1] - self.times[i]), 0, 1))
        G = {}
        for n in self.order:
            M = self.rest[n]
            if n in self.keys:
                M = (1 - a) * self.keys[n][i] + a * self.keys[n][i + 1]
            G[n] = M if self.parent[n] is None else G[self.parent[n]] @ M
        return G

    def pose(self, t):
        """시각 t의 (관절 17개 (17, 3), 겉면 점 (N, 3)), 원점 = 엉덩이.

        Gazebo와 같게 한다 (화면과 겹쳐 확인, 2026-12-11): 위치를 직접 정한 actor는 엉덩이의 이동과 회전을 모두 버린다.
        겉면은 world에 적은 walk.dae를 쓰므로 서기·달리기도 walk의 겉면과 기준 자세로 계산한다.
        """
        G, s = self.bones(t), self.skin
        fix = np.eye(4)
        fix[:3, :3] = s.rest['Hips'][:3, :3]
        M = fix @ np.linalg.inv(G['Hips'])
        G = {n: M @ g for n, g in G.items()}
        T = [G[n] @ s.inv[j] for j, n in enumerate(s.jnames)]
        v = np.zeros((len(s.verts), 3))
        for j, idx in enumerate(s.v_by_joint):
            v[idx] += s.W[idx, j, None] * (s.verts[idx] @ T[j].T)[:, :3]
        kp = np.zeros((17, 3))
        kp[:5] = (np.c_[s.face, np.ones(5)] @ T[s.jnames.index('Head')].T)[:, :3]
        for k, n in BONES.items():
            kp[k] = G[n][:3, 3]
        return kp, v


_SKIN = {}


def base_of(worker):
    if worker not in _SKIN:
        _SKIN[worker] = Actor(worker, 'walk')
    return _SKIN[worker]


def still(worker):
    """서 있는 자세로 굳힌 작업자 모양 파일을 임시 폴더에 만들고 경로를 돌려준다 (발이 원점, x = 앞).

    actor는 실행 중에 넣고 뺄 수 없어서, 갑자기 나타나는 사람·누운 사람 시험은 이 파일을 모델로 넣는다.
    """
    out = os.path.join(tempfile.gettempdir(), f'{worker}_still.dae')
    folder = os.path.join(MODELS, worker)
    if os.path.exists(out) and os.path.getmtime(out) > os.path.getmtime(os.path.join(folder, 'walk.dae')):
        return out
    a = Actor(worker, 'stand')
    v = a.pose(0.5)[1]
    v[:, 2] -= v[:, 2].min()
    with open(os.path.join(folder, 'walk.dae')) as f:
        s = f.read()
    text = ' '.join(f'{q:.5g}' for q in v.ravel())
    s = re.sub(r'(<float_array id="body-pos-array"[^>]*>)[^<]*', lambda m: m.group(1) + text, s)
    s = re.sub(r'<library_(animations|controllers)>.*?</library_\1>', '', s, flags=re.S)
    s = re.sub(r'<node id="rig".*?<node id="mesh"', '<node id="mesh"', s, flags=re.S)
    s = s.replace('<instance_controller url="#rig-skin"><skeleton>#Hips</skeleton>', '<instance_geometry url="#body">')
    s = s.replace('</instance_controller>', '</instance_geometry>')
    s = re.sub(r'<init_from>([^<]+\.(?:jpg|png))</init_from>', lambda m: f'<init_from>{folder}/{m.group(1)}</init_from>', s)
    with open(out, 'w') as f:
        f.write(s)
    return out
