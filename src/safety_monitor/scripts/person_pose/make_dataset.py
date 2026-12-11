"""사람 자세추정 학습 사진 자동 수집: 지게차와 작업자 1~3명(8명 중)을 무작위로 놓고 찍은 뒤 정답(관절·상자·몸 방향·쓰러짐)을 계산해 저장.

  FACTORY_PEOPLE_ALL=true ./factory.sh start --forklift --person --no-gui      # 작업자 8명 모두. 지게차는 이 스크립트가 직접 옮김
  python3 src/safety_monitor/scripts/person_pose/make_dataset.py --scenes 400        # --outbound: 출고장에 팔레트를 채움
저장: experiments/forklift/person_pose/{images,labels}/{train,val,test}/*.jpg·txt (YOLO pose 형식), meta.jsonl, data.yaml

정답을 믿을 수 있는 이유: 관절은 사람 모델의 뼈대를 계산해 투영(actor_model.py), 가려짐은 사람 없는 배경 사진과의 차이로 확인.
test는 지게차가 선 자리(3 m 칸)가 train·val과 겹치지 않는다 → 처음 보는 자리에서의 성적.
작업자 7·8번은 test에만 나온다 → 처음 보는 사람에서의 성적.
"""
import argparse
import json
import math
import os
import random
import subprocess
import threading
import time

import cv2
import numpy as np
import yaml
from actor_model import Actor
from gz.msgs10.image_pb2 import Image
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import AdvertiseMessageOptions, Node
from outbound_pallets import OutboundPallets

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), *['..'] * 4))
OUT = os.path.join(ROOT, 'experiments', 'forklift', 'person_pose')
W, H = 640, 480
CAM_X, CAM_Z, PITCH, HFOV = 0.46, 1.40, 0.30, 2.0          # forklift.urdf.xacro front_camera (화면과 겹쳐 확인)
F = (W / 2) / math.tan(HFOV / 2)
PAD = 300                                                   # 화면 밖으로 나간 몸까지 세기 위한 여백 [화소]
WORKERS, NEW = [f'worker_{i}' for i in range(1, 9)], ('worker_7', 'worker_8')      # NEW: 시험에만 쓰는 사람
FLIP = [0, 2, 1, 4, 3, 6, 5, 8, 7, 10, 9, 12, 11, 14, 13, 16, 15]


def rot(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]])


def quat(r, p, y):
    cr, sr, cp, sp, cy, sy = [g(a / 2) for a in (r, p, y) for g in (math.cos, math.sin)]
    return (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)


def project(P, fork):
    """world 점 (N, 3) → 화소 (N, 2)와 깊이. fork = (x, y, yaw)."""
    d = P - np.array([fork[0], fork[1], 0.0])
    c, s = math.cos(fork[2]), math.sin(fork[2])
    u, v, z = d[:, 0] * c + d[:, 1] * s - CAM_X, -d[:, 0] * s + d[:, 1] * c, d[:, 2] - CAM_Z
    dep = u * math.cos(PITCH) - z * math.sin(PITCH)
    safe = np.where(dep > 0.05, dep, 0.05)
    return np.stack([W / 2 - F * v / safe, H / 2 + F * (-z * math.cos(PITCH) - u * math.sin(PITCH)) / safe], 1), dep


def silhouette(V, dep):
    """겉면 점 → 사람이 차지하는 칸 (여백 포함 그림)."""
    m = np.zeros((H + 2 * PAD, W + 2 * PAD), np.uint8)
    ok = dep > 0.05
    if not ok.any():
        return m > 0
    r = max(1, int(round(0.022 * F / max(np.median(dep[ok]), 0.3))))      # 점 사이를 메울 만큼 (약 2 cm)
    for q in V[ok]:
        if -PAD < q[0] < W + PAD and -PAD < q[1] < H + PAD:
            cv2.circle(m, (int(q[0]) + PAD, int(q[1]) + PAD), r, 1, -1)
    return cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((2 * r + 1, 2 * r + 1), np.uint8)) > 0


class Sim:
    def __init__(self):
        self.node, self.img, self.fork, self.cv = Node(), None, None, threading.Condition()
        self.node.subscribe(Image, '/forklift/camera/image_raw', self.on_img)
        self.node.subscribe(Pose_V, '/world/factory/dynamic_pose/info', self.on_pose)
        self.pub = self.node.advertise('/people/set', Pose_V, AdvertiseMessageOptions())
        time.sleep(2)

    def on_img(self, m):
        with self.cv:
            self.img = (m.header.stamp.sec + m.header.stamp.nsec * 1e-9, m.data)
            self.cv.notify_all()

    def on_pose(self, m):
        for p in m.pose:
            if p.name == 'forklift':
                q = p.orientation
                self.fork = (p.position.x, p.position.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)))

    def shot(self, wait=0.35):
        """지금부터 시뮬레이션 시간으로 wait초 뒤에 찍힌 사진 (BGR)."""
        with self.cv:
            t0, end = self.img[0], time.time() + 20
            while self.img[0] < t0 + wait:
                if not self.cv.wait(5) or time.time() > end:
                    raise RuntimeError('카메라 영상이 안 옴')
            return np.frombuffer(self.img[1], np.uint8).reshape(H, W, 3)[:, :, ::-1].copy()

    def move(self, x, y, yaw):
        # 이 프로세스에서 node.request를 쓰면 영상 콜백과 서로 기다리다 시간 초과가 남 → 별도 명령으로
        req = (f'name: "forklift" position {{x: {x} y: {y} z: 0.01}} '
               f'orientation {{w: {math.cos(yaw / 2)} z: {math.sin(yaw / 2)}}}')
        for _ in range(3):
            r = subprocess.run(['gz', 'service', '-s', '/world/factory/set_pose', '--reqtype', 'gz.msgs.Pose', '--reptype',
                                'gz.msgs.Boolean', '--timeout', '3000', '--req', req], capture_output=True, text=True, timeout=15)
            if 'true' in r.stdout:
                return True
        return False

    def people(self, ps):
        m, by = Pose_V(), {p['who']: p for p in ps}
        for w in WORKERS:
            q = m.pose.add()
            if w in by:
                p = by[w]
                q.name = f"{w}|{p['anim']}|{p['t']:.4f}"
                q.position.x, q.position.y, q.position.z = p['pos']
                q.orientation.w, q.orientation.x, q.orientation.y, q.orientation.z = quat(*p['rpy'])
            else:
                q.name, q.position.z, q.orientation.w = f'{w}|stand|0', -8.0, 1.0
        self.pub.publish(m)


class Map:
    def __init__(self):
        d = os.path.join(ROOT, 'src', 'forklift_navigation', 'maps')
        with open(os.path.join(d, 'warehouse.yaml')) as f:
            y = yaml.safe_load(f)
        g = cv2.imread(os.path.join(d, y['image']), cv2.IMREAD_GRAYSCALE)
        self.res, self.o, self.h = y['resolution'], y['origin'], g.shape[0]
        self.dist = cv2.distanceTransform((g > 250).astype(np.uint8), cv2.DIST_L2, 5) * self.res      # 가장 가까운 물체까지 [m]
        self.x1, self.y1 = self.o[0] + g.shape[1] * self.res, self.o[1] + g.shape[0] * self.res

    def free(self, x, y, r):
        c, w = int((x - self.o[0]) / self.res), self.h - 1 - int((y - self.o[1]) / self.res)
        return 0 <= w < self.dist.shape[0] and 0 <= c < self.dist.shape[1] and self.dist[w, c] > r


def put_people(rng, mp, fork, names, actors, pallets=()):
    ps = []
    for who in rng.sample(names, rng.choices([1, 2, 3], [4, 4, 2])[0]):
        for _try in range(60):
            d = rng.uniform(0.9, 3.5) if rng.random() < 0.5 else rng.uniform(3.5, 9.0)
            a = fork[2] + rng.uniform(-1.05, 1.05)
            x, y = fork[0] + CAM_X * math.cos(fork[2]) + d * math.cos(a), fork[1] + CAM_X * math.sin(fork[2]) + d * math.sin(a)
            lying = rng.random() < 0.22
            if not mp.free(x, y, 0.75 if lying else 0.3) or any(math.hypot(x - p['pos'][0], y - p['pos'][1]) < 0.9 for p in ps) \
                    or any(math.hypot(x - q[0], y - q[1]) < (1.2 if lying else 0.55) for q in pallets):      # 팔레트와 겹치지 않게
                continue
            if lying:
                j = lambda: rng.uniform(-0.2, 0.2)                                        # noqa: E731
                side = rng.random() < 0.35                                                # 옆으로 누움 / 엎드림·바로 누움
                rpy = (rng.choice([-1, 1]) * math.pi / 2 + j(), j(), 0) if side else (j(), rng.choice([-1, 1]) * math.pi / 2 + j(), 0)
                z = 0.24 if side else 0.15
            else:
                rpy, z = (0, 0, 0), None
            an = rng.choices(['walk', 'stand', 'run'], [6, 3, 1])[0]
            z = actors[who, an].hip if z is None else z
            ps.append(dict(who=who, anim=an, t=rng.uniform(0.05, {'walk': 5.7, 'stand': 8.2, 'run': 7.8}[an]), pos=(x, y, z),
                           rpy=(rpy[0], rpy[1], rng.uniform(-math.pi, math.pi)), lying=lying, d=d))
            break
    return ps


def label(ps, fork, img, bg, actors):
    """정답 만들기. 애매하게 조금만 보이는 사람이 있으면 None (그 사진은 버림)."""
    diff = np.abs(img.astype(int) - bg.astype(int)).max(2) > 10
    diff = cv2.dilate(diff.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
    cam = np.array([fork[0] + CAM_X * math.cos(fork[2]), fork[1] + CAM_X * math.sin(fork[2])])
    near, out = np.zeros((H, W), bool), []
    for p in sorted(ps, key=lambda q: math.hypot(q['pos'][0] - cam[0], q['pos'][1] - cam[1])):
        kp, v = actors[p['who'], p['anim']].pose(p['t'])
        R, o = rot(*p['rpy']), np.array(p['pos'])
        (V, dv), (K, dk) = project(v @ R.T + o, fork), project(kp @ R.T + o, fork)
        full = silhouette(V, dv)
        inside = full[PAD:PAD + H, PAD:PAD + W]
        seen = inside & diff & ~near
        near = near | inside
        n = int(seen.sum())
        frac = n / max(int(full.sum()), 1)
        if frac < 0.02 or n < 15:
            continue                                        # 안 보임
        if frac < 0.15 or n < 60:
            return None                                     # 애매함
        ys, xs = np.nonzero(seen)
        box = [int(xs.min()), int(ys.min()), int(xs.max()) + 1, int(ys.max()) + 1]
        vis = []
        for q, dd in zip(K, dk):
            if dd < 0.05 or not (0 <= q[0] < W and 0 <= q[1] < H):
                vis.append(0)
            else:
                a, b = int(q[0]), int(q[1])
                vis.append(2 if seen[max(0, b - 3):b + 4, max(0, a - 3):a + 4].any() else 1)
        to_cam = math.atan2(cam[1] - o[1], cam[0] - o[0])
        rel = math.remainder(p['rpy'][2] - to_cam, 2 * math.pi)                 # 0 = 지게차를 봄, ±π = 등짐
        out.append(dict(box=box, kp=[[round(float(a), 1), round(float(b), 1), c] for (a, b), c in zip(K, vis)], rel=round(rel, 4),
                        fallen=p['lying'], d=round(p['d'], 2), anim=p['anim'], who=p['who'], seen=round(frac, 2),
                        cut=box[0] < 3 or box[2] > W - 3))
    return out


def save(split, name, img, people):
    cv2.imwrite(os.path.join(OUT, 'images', split, name + '.jpg'), img, [cv2.IMWRITE_JPEG_QUALITY, 95])
    with open(os.path.join(OUT, 'labels', split, name + '.txt'), 'w') as f:
        for p in people:
            x1, y1, x2, y2 = p['box']
            v = [0, (x1 + x2) / 2 / W, (y1 + y2) / 2 / H, (x2 - x1) / W, (y2 - y1) / H]
            for a, b, c in p['kp']:
                v += [a / W, b / H, c] if c else [0, 0, 0]
            f.write(' '.join(f'{q:.5g}' for q in v) + '\n')
    with open(os.path.join(OUT, 'meta.jsonl'), 'a') as f:
        f.write(json.dumps(dict(split=split, name=name, people=people), ensure_ascii=False) + '\n')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--scenes', type=int, default=400, help='지게차를 놓는 자리 수')
    ap.add_argument('--per', type=int, default=6, help='자리마다 사람 배치 수')
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--outbound', action='store_true', help='출고장에 팔레트를 채우고, 절반은 출고장 쪽을 보게 함')
    a = ap.parse_args()
    rng, mp, sim = random.Random(a.seed), Map(), Sim()
    actors = {(w, k): Actor(w, k) for w in WORKERS for k in ('walk', 'stand', 'run')}
    for s in ('train', 'val', 'test'):
        for k in ('images', 'labels'):
            os.makedirs(os.path.join(OUT, k, s), exist_ok=True)
    with open(os.path.join(OUT, 'data.yaml'), 'w') as f:
        yaml.safe_dump(dict(path=OUT, train='images/train', val='images/val', test='images/test', kpt_shape=[17, 3],
                            flip_idx=FLIP, names={0: 'person'}), f, allow_unicode=True)
    show = OutboundPallets(rng) if a.outbound else None
    count, t0 = dict(train=0, val=0, test=0), time.time()
    for s in range(a.scenes):
        while True:
            x, y = rng.uniform(mp.o[0], mp.x1), rng.uniform(mp.o[1], mp.y1)
            if mp.free(x, y, 0.9):
                break
        tile = (int((x - mp.o[0]) // 3), int((y - mp.o[1]) // 3))
        split = 'test' if (tile[0] * 7 + tile[1] * 3) % 6 == 0 else ('val' if rng.random() < 0.12 else 'train')
        sim.people([])
        yaw = rng.uniform(-math.pi, math.pi)
        if show:
            show.shuffle()
            if s % 2 == 0:
                yaw = math.atan2(rng.uniform(-1.5, 1.5) - y, -8.3 - x) + rng.uniform(-0.7, 0.7)
        if not sim.move(x, y, yaw):
            print('지게차를 못 옮김', flush=True)
            continue
        bg, fork = sim.shot(1.0), sim.fork
        if s % 2 == 0:
            save(split, f's{a.seed}_{s:04d}_bg', bg, [])                          # 사람 없는 사진도 배움 (헛것 줄이기)
            count[split] += 1
        for k in range(a.per):
            ps = put_people(rng, mp, fork, WORKERS if split == 'test' else [w for w in WORKERS if w not in NEW], actors, show.used if show else ())
            sim.people(ps)
            img = sim.shot()
            if math.hypot(sim.fork[0] - fork[0], sim.fork[1] - fork[1]) > 0.01 or abs(math.remainder(sim.fork[2] - fork[2], 6.2832)) > 0.005:
                break                                                             # 지게차가 밀림 → 라벨이 틀어짐
            lab = label(ps, fork, img, bg, actors)
            if lab is None:
                continue
            save(split, f's{a.seed}_{s:04d}_{k}', img, lab)
            count[split] += 1
        if s % 10 == 9:
            print(f'{s + 1}/{a.scenes} 자리, 사진 {count}, {time.time() - t0:.0f}초', flush=True)
    print('끝', count, flush=True)
    os._exit(0)


if __name__ == '__main__':
    main()
