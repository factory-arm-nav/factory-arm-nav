"""사람 자세추정 학습과 성적 비교 (사진: make_dataset.py).

  python3 train.py base                 # ① 공개 모델(yolo11n-pose)의 지금 성적
  python3 train.py yolo --epochs 15     # ② 관절 모델 이어서 학습 → models/person_pose_forklift.pt
  python3 train.py head                 # ③ 관절 → 방향·쓰러짐 신경망 → models/person_head.npz
  python3 train.py eval                 # ④ 시험 사진(처음 보는 자리)에서 비교 → results.json
"""
import argparse
import glob
import json
import math
import os
import shutil
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.realpath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, *['..'] * 4))
sys.path.insert(0, os.path.join(ROOT, 'src', 'safety_monitor'))
from safety_monitor.person_head import H, W, PersonHead, features, too_low  # noqa: E402

DATA = os.path.join(ROOT, 'experiments', 'forklift', 'person_pose')
PUB = os.path.join(ROOT, 'models', 'yolo11n-pose.pt')
OURS = os.path.join(ROOT, 'models', 'person_pose_forklift.pt')
HEAD = os.path.join(ROOT, 'models', 'person_head.npz')
HEAD_PUB = os.path.join(DATA, 'person_head_public.npz')        # 비교용: 공개 모델 관절로 학습한 판단 신경망
FLIP = [0, 2, 1, 4, 3, 6, 5, 8, 7, 10, 9, 12, 11, 14, 13, 16, 15]
NEW = ('worker_7', 'worker_8')                                  # 시험에만 나오는 작업자 (make_dataset.py)
BACK = math.radians(100)                                        # 이보다 돌아서 있으면 '지게차를 못 보는 사람'
CONF = {'person_pose_forklift.pt': 0.5}                          # 안전 모니터와 같은 값 (그 밖의 모델은 0.35)


def load(split):
    with open(os.path.join(DATA, 'meta.jsonl')) as f:
        return [m for m in map(json.loads, f) if m['split'] == split]


def iou(a, b):
    w, h = min(a[2], b[2]) - max(a[0], b[0]), min(a[3], b[3]) - max(a[1], b[1])
    i = max(w, 0) * max(h, 0)
    return i / ((a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - i + 1e-9)


def predict(model, split):
    """사진마다 (정답, [검출 (상자, 신뢰도, 관절, 관절 신뢰도)])."""
    import torch
    from ultralytics import YOLO
    dev = 'cuda:0' if torch.cuda.is_available() else 'cpu'
    net, out = YOLO(model), []
    for m in load(split):
        r = net.predict(cv2.imread(os.path.join(DATA, 'images', split, m['name'] + '.jpg')), conf=CONF.get(os.path.basename(model), 0.35), classes=[0], device=dev, verbose=False)[0]
        k = r.keypoints
        out.append((m['people'], [(b, float(c), k.xy[i].cpu().numpy(), k.conf[i].cpu().numpy())
                                  for i, (b, c) in enumerate(zip(r.boxes.xyxy.cpu().numpy(), r.boxes.conf.cpu()))] if len(r.boxes) else []))
    return out


def match(gts, dets):
    """(정답, 검출 또는 None) 짝과 남은 검출 수."""
    left, pairs = list(range(len(dets))), []
    for g in sorted(gts, key=lambda g: -(g['box'][2] - g['box'][0]) * (g['box'][3] - g['box'][1])):
        best = max(left, key=lambda i: iou(g['box'], dets[i][0]), default=None)
        if best is not None and iou(g['box'], dets[best][0]) >= 0.5:
            left.remove(best)
            pairs.append((g, dets[best]))
        else:
            pairs.append((g, None))
    # 이미 찾은 사람의 몸 일부를 또 찾은 것은 헛것이 아님
    ghosts = [i for i in left if all(iou(g['box'], dets[i][0]) < 0.1 for g in gts)]
    return pairs, len(ghosts)


# ---------------------------------------------------------------- 지금 안전 모니터가 쓰던 규칙 (비교 기준)
def rule(kp, kc, box):
    """(방향 추측 rad, 쓰러짐). 방향: 왼어깨가 화면 오른쪽에 있으면 정면, 아니면 뒷면."""
    x1, y1, x2, y2 = box
    if all(kc[j] > 0.5 for j in (5, 6, 11, 12)):
        s, h = (kp[5] + kp[6]) / 2, (kp[11] + kp[12]) / 2
        fallen = math.degrees(math.atan2(abs(s[0] - h[0]), abs(s[1] - h[1]) + 1e-6)) > 60
    else:
        fallen = not (x1 < 4 or x2 > W - 4) and x2 - x1 > 1.3 * (y2 - y1)
    fallen = fallen or too_low(box)
    return 0.0 if kp[5][0] > kp[6][0] else math.pi, float(fallen)


def score(pred, judge):
    """성적표. judge(kp, kc, box) → (방향, 쓰러짐 확률)."""
    n = dict(all=0, near=0, lying=0, cut=0, new=0)
    hit, ghosts, kerr, ang, back, fall = dict(n), 0, [], [], [], []
    for gts, dets in pred:
        pairs, g = match(gts, dets)
        ghosts += g
        for p, d in pairs:
            keys = ['all'] + ['near'] * (p['d'] <= 5) + ['lying'] * p['fallen'] + ['cut'] * p['cut'] + ['new'] * (p['who'] in NEW)
            for k in keys:
                n[k] += 1
                hit[k] += d is not None
            if d is None:
                fall.append((p['fallen'], None))
                continue
            size = max(p['box'][2] - p['box'][0], p['box'][3] - p['box'][1])
            kerr += [math.hypot(d[2][i][0] - q[0], d[2][i][1] - q[1]) / size for i, q in enumerate(p['kp']) if q[2] == 2]
            rel, f = judge(d[2], d[3], d[0])
            fall.append((p['fallen'], f > 0.5))
            if not p['fallen'] and p['d'] <= 6:                  # 방향은 서 있는 6 m 안 사람 (안전에 쓰는 범위)
                ang.append(abs(math.remainder(rel - p['rel'], 2 * math.pi)))
                back.append((abs(p['rel']) > BACK, abs(rel) > BACK))
    pct = lambda a: round(100 * float(np.mean(a)), 1) if len(a) else None                # noqa: E731
    return {'사람 수': n['all'], '사진 수': len(pred),
            '찾음 % (전체)': pct([1] * hit['all'] + [0] * (n['all'] - hit['all'])),
            '찾음 % (5 m 안)': round(100 * hit['near'] / max(n['near'], 1), 1),
            '찾음 % (누운 사람)': round(100 * hit['lying'] / max(n['lying'], 1), 1),
            '찾음 % (화면 끝에 잘림)': round(100 * hit['cut'] / max(n['cut'], 1), 1),
            '찾음 % (학습에 없던 작업자 2명)': round(100 * hit['new'] / max(n['new'], 1), 1),
            '헛것 (사진 100장당)': round(100 * ghosts / len(pred), 1),
            '관절 오차 % (몸 크기 대비, 가운데값)': round(100 * float(np.median(kerr)), 1),
            '관절 맞음 % (오차 10 % 안)': pct([e < 0.1 for e in kerr]),
            '방향 오차 평균 °': round(math.degrees(float(np.mean(ang))), 1),
            '등진 사람 판별 %': pct([a == b for a, b in back]),
            '등진 사람 찾아냄 %': pct([b for a, b in back if a]),
            '보는 사람을 등졌다고 함 %': pct([b for a, b in back if not a]),
            '쓰러짐 찾아냄 % (못 찾은 사람 포함)': pct([bool(b) for a, b in fall if a]),
            '쓰러짐 헛경보 %': pct([bool(b) for a, b in fall if not a and b is not None])}


def empty(model):
    """사람 없는 시험 사진에서 사람이 있다고 한 장수 '잘못 본 장 / 전체' (full = 로봇팔·상자가 있는 전체 시뮬레이션)."""
    from ultralytics import YOLO
    net, out = YOLO(model), {}
    for f in sorted(glob.glob(os.path.join(DATA, 'empty', 'test', '*.jpg'))):
        k = os.path.basename(f).split('_')[0]
        hit = len(net.predict(f, conf=CONF.get(os.path.basename(model), 0.35), classes=[0], verbose=False)[0].boxes) > 0
        out.setdefault(k, []).append(hit)
    return {f'사람 없는 사진 오탐 ({k})': f'{sum(v)} / {len(v)}' for k, v in out.items()}


def samples(pred):
    X, Y = [], []
    for gts, dets in pred:
        for p, d in match(gts, dets)[0]:
            if d is not None:
                X.append((d[2], d[3], d[0]))
                Y.append((math.cos(p['rel']), math.sin(p['rel']), float(p['fallen'])))
    return X, np.array(Y, np.float32)


def flip(kp, kc, box):
    kp = np.asarray(kp)[FLIP].copy()
    kp[:, 0] = W - kp[:, 0]
    return kp, np.asarray(kc)[FLIP], (W - box[2], box[1], W - box[0], box[3])


def train_head(model, path):
    """방향·쓰러짐 신경망 학습. 관절을 조금씩 흔들고 좌우로 뒤집어 양을 늘림. 검증 사진에서 가장 좋은 때를 저장."""
    import torch
    torch.manual_seed(0)
    rng = np.random.default_rng(0)
    (X, Y), (Xv, Yv) = samples(predict(model, 'train')), samples(predict(model, 'val'))
    X, Y = X + [flip(*x) for x in X], np.r_[Y, Y * np.array([1, -1, 1], np.float32)]
    Fv = np.stack([features(*x) for x in Xv])
    base = np.stack([features(*x) for x in X])
    mean, std = base.mean(0), base.std(0) + 0.05
    net = torch.nn.Sequential(torch.nn.Linear(base.shape[1], 96), torch.nn.ReLU(), torch.nn.Dropout(0.1),
                              torch.nn.Linear(96, 64), torch.nn.ReLU(), torch.nn.Linear(64, 3))
    opt = torch.optim.AdamW(net.parameters(), 2e-3, weight_decay=1e-3)
    epochs = 150
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, epochs)
    tv, ty, best = torch.tensor((Fv - mean) / std), torch.tensor(Yv), 1e9

    def loss_of(out, y):
        stand = 1 - y[:, 2]                                       # 누운 사람의 방향은 배우지 않음
        return (((out[:, :2] - y[:, :2]) ** 2).sum(1) * stand).sum() / stand.sum().clamp(1) \
            + torch.nn.functional.binary_cross_entropy_with_logits(out[:, 2], y[:, 2])
    for e in range(epochs):
        net.train()
        F = base.copy()
        F[:, :34] += rng.normal(0, 0.015, (len(F), 34)).astype(np.float32) * (F[:, :34] != 0)
        F, idx = torch.tensor((F - mean) / std), rng.permutation(len(F))
        for i in range(0, len(idx), 64):
            j = idx[i:i + 64]
            opt.zero_grad()
            loss_of(net(F[j]), torch.tensor(Y[j])).backward()
            opt.step()
        sched.step()
        net.eval()
        with torch.no_grad():
            v = float(loss_of(net(tv), ty))
        if v < best:
            best = v
            lin = [m for m in net if isinstance(m, torch.nn.Linear)]
            np.savez(path, mean=mean, std=std, n=len(lin), **{f'w{i}': m.weight.detach().numpy().copy() for i, m in enumerate(lin)},
                     **{f'b{i}': m.bias.detach().numpy().copy() for i, m in enumerate(lin)})
    print(f'판단 신경망: 학습 {len(X)}명(뒤집기 포함), 검증 {len(Xv)}명, 검증 손실 {best:.3f} → {path}', flush=True)


def table(res):
    cols = list(res)
    print('| 항목 | ' + ' | '.join(cols) + ' |\n|---|' + '---|' * len(cols))
    for k in res[cols[0]]:
        print(f'| {k} | ' + ' | '.join(str(res[c][k]) for c in cols) + ' |')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('what', choices=['base', 'yolo', 'head', 'eval'])
    ap.add_argument('--epochs', type=int, default=15)
    ap.add_argument('--split', default='test')
    ap.add_argument('--more', action='store_true', help='yolo: 공개 모델 대신 지금 학습한 모델에서 이어서')
    a = ap.parse_args()
    import torch
    torch.set_num_threads(6)
    if a.what == 'base':
        table({'공개 모델 + 규칙': score(predict(PUB, a.split), rule)})
    elif a.what == 'yolo':
        import torch
        from ultralytics import YOLO
        dev = '0' if torch.cuda.is_available() else 'cpu'
        # 앞부분(특징 뽑는 층)은 공개 모델 그대로 두고 뒤만 배움: 사진이 적어 통째로 배우면 이 작업자들만 외움
        # 색(h, s, v)을 크게 바꿔 정해진 작업복·안전모 색에만 맞춰지지 않게 함
        # 사람 없는 사진(empty_scenes.py)은 라벨 파일 없이 넣으면 '아무도 없음'으로 배움
        for f in glob.glob(os.path.join(DATA, 'empty', 'train', '*.jpg')):
            shutil.copy(f, os.path.join(DATA, 'images', 'train', 'empty_' + os.path.basename(f)))
        r = YOLO(OURS if a.more else PUB).train(data=os.path.join(DATA, 'data.yaml'), epochs=a.epochs, imgsz=640, batch=16, device=dev, workers=4,
                            freeze=10, optimizer='AdamW', lr0=5e-4 if a.more else 1e-3, lrf=0.05, warmup_epochs=1, hsv_h=0.4, hsv_s=0.7, hsv_v=0.4,
                            mosaic=0.5, close_mosaic=4, scale=0.3, translate=0.05, erasing=0.0, plots=False, seed=0,
                            project=os.path.join(DATA, 'runs'), name='yolo', exist_ok=True)
        shutil.copy(os.path.join(str(r.save_dir) if r is not None else os.path.join(DATA, 'runs', 'yolo'), 'weights', 'best.pt'), OURS)
        print('저장:', OURS)
    elif a.what == 'head':
        train_head(OURS, HEAD)
        train_head(PUB, HEAD_PUB)
    else:
        pub, ours = predict(PUB, a.split), predict(OURS, a.split)
        res = {'공개 모델 + 규칙 (전)': score(pub, rule), '공개 모델 + 판단 신경망': score(pub, PersonHead(HEAD_PUB)),
               '학습한 모델 + 판단 신경망 (후)': score(ours, PersonHead(HEAD))}
        for c, m in zip(res, (PUB, PUB, OURS)):
            res[c].update(empty(m))
        table(res)
        with open(os.path.join(DATA, f'results_{a.split}.json'), 'w') as f:
            json.dump(res, f, ensure_ascii=False, indent=1)


if __name__ == '__main__':
    main()
