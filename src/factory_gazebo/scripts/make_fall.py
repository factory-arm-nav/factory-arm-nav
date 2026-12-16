"""넘어졌다 일어나는 동작 만들기: 작업자마다 models/worker_N/fall.dae(관절)와 fall.json(엉덩이 높이·기울기·앞뒤 이동)을 저장.

  .venv/bin/python src/factory_gazebo/scripts/make_fall.py [--plot 그림.png]

동작: 서기 → 무릎이 꺾이며 주저앉음 → 뒤로 누움(DOWN초에서 멈춰 있음) → 윗몸 일으킴 → 쪼그림 → 서기.
위치를 직접 정하는 actor는 Gazebo가 엉덩이의 이동·회전을 버리므로, 그 몫은 people_controller.py가 fall.json을 보고 넣는다.
각도는 옆에서 본 값 [도]. 골반·등: 0 = 곧게, + = 앞으로 숙임. 넓적다리·정강이: 0 = 아래, 90 = 앞으로 수평. 발: 0 = 바닥에 평평, - = 발끝이 위.
"""
import argparse
import json
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'safety_monitor', 'scripts', 'person_pose'))
from actor_model import MODELS, Actor  # noqa: E402

HZ, DOWN = 20, 1.5
#       초    골반  등  넓적다리 정강이 발  팔(몸 기준 앞으로) 팔꿈치 팔벌림  바닥에 붙은 곳
KEYS = [(0.00,   0,   0,   0,   0,   0,   0,  10,   0, 'foot'),
        (0.35,  -4,  12,  38, -22,   0,  25,  35,  15, 'foot'),
        (0.70, -20,  22,  80, -12,   0,  60,  35,  30, 'foot'),
        (1.00, -42,  20, 102,  42, -15,  35,  25,  35, 'hip'),
        (1.40, -90,   0,  90,  86, -65,  12,  15,  35, 'hip'),
        (1.50, -90,   0,  90,  86, -65,  12,  15,  35, 'hip'),
        (1.90, -80,  25, 100,  62, -30,  10,  25,  30, 'hip'),
        (2.60, -22,  25, 118,  38,   0, -25,  10,  20, 'hip'),
        (3.10,  -5,  30, 118,   5,   0,  20,  30,  15, 'hip'),
        (3.80,  25,  25, 100, -32,   0,  55,  30,  10, 'foot'),
        (4.50,  28,  12,  55, -25,   0,  30,  25,   5, 'foot'),
        (5.20,   0,   0,   0,   0,   0,   0,  10,   0, 'foot')]


def rot(axis, deg):
    c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg))
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]] if axis == 'y' else [[1, 0, 0], [0, c, -s], [0, s, c]])


def curve(times):
    """정한 자세 사이를 부드럽게 (자세마다 속도를 앞뒤 기울기로 맞춘 3차 곡선, 꺾이는 곳은 멈춤)."""
    kt = np.array([k[0] for k in KEYS])
    kv = np.array([k[1:9] for k in KEYS], float)
    d = np.diff(kv, axis=0) / np.diff(kt)[:, None]
    m = np.zeros_like(kv)
    same = d[:-1] * d[1:] > 0
    m[1:-1] = np.where(same, 2 * d[:-1] * d[1:] / np.where(same, d[:-1] + d[1:], 1), 0)
    out = []
    for t in times:
        i = int(np.clip(np.searchsorted(kt, t, 'right') - 1, 0, len(kt) - 2))
        h = kt[i + 1] - kt[i]
        u = (t - kt[i]) / h
        out.append((2 * u**3 - 3 * u**2 + 1) * kv[i] + (u**3 - 2 * u**2 + u) * h * m[i]
                   + (-2 * u**3 + 3 * u**2) * kv[i + 1] + (u**3 - u**2) * h * m[i + 1])
    return np.array(out)


def make(worker):
    a = Actor(worker, 'stand')
    s = a.skin
    raw = a.bones(0.5)
    fix = np.eye(4)
    fix[:3, :3] = s.rest['Hips'][:3, :3]
    M = fix @ np.linalg.inv(raw['Hips'])
    base = {n: M @ g for n, g in raw.items()}                      # 엉덩이가 원점인 서 있는 자세 (앞 x, 왼쪽 y, 위 z)
    times = np.round(np.arange(0, KEYS[-1][0] + 1e-6, 1 / HZ), 4)
    local, root, clouds, px, prev = {n: [] for n in a.order}, [], [], 0.0, None
    arm = np.array([any(k in n for k in ('Arm', 'Hand', 'Finger', 'Thumb')) for n in s.jnames])
    body = s.W[:, arm].sum(1) < 0.05                               # 팔을 뺀 몸: 바닥 높이를 맞추는 데 씀
    ground = [k[9] for k in KEYS]
    # 누워 있는 자세의 팔이 바닥 밑으로 조금 들어가는 것은 봐줌
    for t, (pel, back, th, sh, ft, up, elbow, out) in zip(times, curve(times)):
        turn = {}
        for n in a.order:
            p = a.parent[n]
            side = 1 if n.startswith('L') and n != 'LowerBack' else -1
            if n == 'Hips':
                turn[n] = np.eye(3)
            elif n.endswith('UpLeg'):
                turn[n] = rot('x', side * min(abs(th) / 100, 1) * 7) @ rot('y', -(th + pel))         # 앉을 때 무릎을 조금 벌림
            elif n.endswith('Leg'):
                turn[n] = turn[p] @ rot('y', th - sh)
            elif n.endswith('Foot'):
                turn[n] = rot('y', ft - pel)
            elif n in ('LowerBack', 'Spine', 'Spine1', 'Neck'):
                turn[n] = rot('y', back / 3) @ turn[p] if n != 'Neck' else turn[p]
            elif n in ('LeftArm', 'RightArm'):
                turn[n] = turn[p] @ rot('x', side * out) @ rot('y', -up)
            elif n.endswith('ForeArm'):
                turn[n] = turn[p] @ rot('y', -elbow + 10)
            else:
                turn[n] = turn[p]
        G = {}
        for n in a.order:
            g, p = np.eye(4), a.parent[n]
            g[:3, :3] = turn[n] @ base[n][:3, :3]
            g[:3, 3] = base[n][:3, 3] if p is None else G[p][:3, 3] + turn[p] @ (base[n][:3, 3] - base[p][:3, 3])
            G[n] = g
            local[n].append(raw[n] if p is None else np.linalg.inv(G[p]) @ g)
        v = np.zeros((len(s.verts), 3))
        for j, idx in enumerate(s.v_by_joint):
            v[idx] += s.W[idx, j, None] * (s.verts[idx] @ (G[s.jnames[j]] @ s.inv[j]).T)[:, :3]
        R = rot('y', pel)
        v = v @ R.T
        foot = (R @ (G['LeftFoot'][:3, 3] + G['RightFoot'][:3, 3]) / 2)[0]
        i = int(np.clip(np.searchsorted([k[0] for k in KEYS], t) - 1, 0, None))
        if prev is not None and ground[i] == 'foot' and ground[min(i + 1, len(KEYS) - 1)] == 'foot' or prev is not None and t > 3.1:
            px += prev - foot                                      # 발이 미끄러지지 않게 엉덩이를 옮김
        prev = foot
        z = -v[body, 2].min()
        root.append([round(float(q), 4) for q in (t, px, z, np.radians(pel))])
        clouds.append(v + [px, 0, z])
    # 서 있는 동작 파일에서 움직임만 바꿔 씀
    folder = os.path.join(MODELS, worker)
    with open(os.path.join(folder, 'stand.dae')) as f:
        text = f.read()
    fmt = lambda x: ' '.join(f'{q:.5g}' for q in np.ravel(x))      # noqa: E731
    c = len(times)
    for n in a.order:
        for part, val, num in (('in', fmt(times), c), ('out', fmt(local[n]), 16 * c)):
            text, k = re.subn(rf'<float_array id="{n}-{part}-array" count="\d+">[^<]*', f'<float_array id="{n}-{part}-array" count="{num}">{val}', text)
            assert k == 1, (worker, n, part)
            text = re.sub(rf'(<accessor source="#{n}-{part}-array" count=)"\d+"', rf'\1"{c}"', text)
        text = re.sub(rf'<Name_array id="{n}-ip-array" count="\d+">[^<]*', f'<Name_array id="{n}-ip-array" count="{c}">{" ".join(["LINEAR"] * c)}', text)
        text = re.sub(rf'(<accessor source="#{n}-ip-array" count=)"\d+"', rf'\1"{c}"', text)
    with open(os.path.join(folder, 'fall.dae'), 'w') as f:
        f.write(text)
    with open(os.path.join(folder, 'fall.json'), 'w') as f:
        json.dump(dict(down=DOWN, end=float(times[-1]), root=root), f)
    return times, root, clouds


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--plot')
    arg = ap.parse_args()
    for w in range(1, 9):
        times, root, clouds = make(f'worker_{w}')
        print(f'worker_{w}: 누운 엉덩이 높이 {root[int(DOWN * HZ)][2]:.2f} m, 끝날 때 앞뒤 이동 {root[-1][1]:+.2f} m')
        if w == 1 and arg.plot:
            import matplotlib
            matplotlib.use('Agg')
            import matplotlib.pyplot as plt
            pick = [0, .35, .7, .85, 1.0, 1.2, 1.5, 1.9, 2.25, 2.6, 3.1, 3.45, 3.8, 4.15, 4.5, 5.2]
            fig, ax = plt.subplots(4, 4, figsize=(16, 14))
            for q, t in zip(ax.flat, pick):
                v = clouds[int(round(t * HZ))]
                q.scatter(v[:, 0], v[:, 2], s=.3, c=v[:, 1], cmap='coolwarm')
                q.axhline(0, c='k')
                q.set(xlim=(-1.4, 1.2), ylim=(-.2, 1.9), aspect='equal', title=f'{t:.2f}s')
            fig.tight_layout()
            fig.savefig(arg.plot, dpi=60)
