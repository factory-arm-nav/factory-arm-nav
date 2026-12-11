"""관절 17개 → 몸 방향(지게차를 보고 있나)과 쓰러짐. 작은 신경망 (학습: scripts/person_pose/train.py).

  rel    : 사람이 보는 방향 [rad]. 0 = 지게차를 정면으로 봄, ±π = 등짐
  fallen : 쓰러져 있을 확률 0~1 (거리에 비해 키가 절반도 안 되면 1)
계산은 numpy만 쓴다 (한 사람 0.1 ms 이하). 가중치 = models/person_head.npz
"""
import math

import numpy as np

W, H = 640, 480


def features(kp, kc, box):
    """관절 (17, 2) 화소, 신뢰도 (17,), 상자 (x1, y1, x2, y2) → 입력 56개. 크기·위치에 덜 휘둘리게 상자 기준으로 바꿈."""
    x1, y1, x2, y2 = box
    s = max(x2 - x1, y2 - y1, 1.0)
    c = np.array([(x1 + x2) / 2, (y1 + y2) / 2])
    kc = np.clip(np.asarray(kc, float), 0, 1)
    q = np.clip((np.asarray(kp, float) - c) / s, -1.5, 1.5) * (kc[:, None] > 0.05)
    return np.r_[q.ravel(), kc, (x2 - x1) / s, (y2 - y1) / s, c[0] / W - 0.5, y2 / H - 0.5, s / H].astype(np.float32)


def too_low(box, pitch=0.30, height=1.40, hfov=2.0, person=1.7):
    """발끝 거리에 키 1.7 m로 서 있을 때 보여야 할 높이의 절반도 안 되면 True (카메라 값은 forklift.urdf.xacro).

    발을 지게차 쪽으로 하고 엎드리면 관절 모양이 선 사람과 거의 같아 신경망도 놓침 (2026-12-11 시험) → 크기로 잡음.
    """
    y1, y2 = float(box[1]), float(box[3])
    f = (W / 2) / math.tan(hfov / 2)
    yr = (y2 - H / 2) / f
    down = math.sin(pitch) + yr * math.cos(pitch)
    if y2 >= H - 2 or down <= 0.02:
        return False                                              # 발이 화면 밖이거나 지평선 위
    fwd = height / down * (math.cos(pitch) - yr * math.sin(pitch))        # 발끝까지 앞쪽 거리
    if fwd >= 6.0:
        return False                                              # 멀어서 화소가 모자람
    depth = fwd * math.cos(pitch) + (height - person) * math.sin(pitch)
    head = H / 2 + f * ((height - person) * math.cos(pitch) - fwd * math.sin(pitch)) / max(depth, 0.1)
    return y2 - y1 < 0.5 * (y2 - max(head, 0.0))


class PersonHead:
    def __init__(self, path):
        d = np.load(path)
        self.mean, self.std = d['mean'], d['std']
        self.layers = [(d[f'w{i}'], d[f'b{i}']) for i in range(int(d['n']))]

    def __call__(self, kp, kc, box):
        x = (features(kp, kc, box) - self.mean) / self.std
        for i, (w, b) in enumerate(self.layers):
            x = w @ x + b
            if i < len(self.layers) - 1:
                x = np.maximum(x, 0)
        p = 1 / (1 + math.exp(-max(-30.0, min(30.0, float(x[2])))))
        return math.atan2(x[1], x[0]), 1.0 if too_low(box) else p
