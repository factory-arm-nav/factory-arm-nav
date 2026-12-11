"""작업자 모델 만들기: 성별·나이·키·체형·얼굴이 다른 사람에게 작업복·작업화·형광 조끼·안전모를 입혀 Gazebo actor 파일로 저장.

재료 (모두 CC0): MakeHuman 기본 몸·체형 https://github.com/makehumancommunity/makehuman
                 MakeHuman system assets, shoes01 묶음 https://static.makehumancommunity.org/assets/assetpacks.html
안전모·형광 조끼는 이 파일이 직접 만든다. 동작(걷기·서기·달리기)은 Gazebo Fuel의 Mingfei/actor에서 가져와 사람마다 뼈 길이를 바꿔 넣음.

  python3 src/factory_gazebo/scripts/make_workers.py --mh <makehuman 폴더> --assets <묶음을 푼 폴더>
결과: src/factory_gazebo/models/worker_N/{walk,stand,run}.dae, 그림, worker.json(키, 엉덩이 높이, 얼굴 점)
"""
import argparse
import glob
import json
import os
import xml.etree.ElementTree as ET

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.realpath(__file__))
OUT = os.path.join(os.path.dirname(HERE), 'models')
NAVY, KHAKI, GREY, BLACK, BLUE, OLIVE, WINE = (52, 66, 98), (166, 148, 112), (118, 124, 130), (52, 54, 58), (72, 104, 150), (96, 104, 78), (112, 58, 58)
ORANGE, LIME = (255, 106, 20), (206, 240, 40)
# 이름: (인종, 성별, 나이 0 젊음~1 나이 듦, 근육 -1~1, 살 -1~1, 키 m, 옷, 윗옷색, 바지색, 신발, 조끼, 안전모, 머리카락, 피부)
WORKERS = {
    1: dict(race='asian', sex='male', old=.15, muscle=.3, fat=.0, height=1.74, suit='male_casualsuit01', top=GREY, bottom=NAVY, shoes='shoes03', vest=ORANGE, helmet=(250, 200, 20), hair='short02', skin='young_asian_male'),
    2: dict(race='asian', sex='female', old=.1, muscle=.0, fat=-.2, height=1.60, suit='male_casualsuit01', top=BLUE, bottom=BLACK, shoes='toigo_ankle_boots_male', vest=LIME, helmet=(245, 245, 245), hair='ponytail01', skin='young_asian_female'),
    3: dict(race='asian', sex='male', old=.75, muscle=-.1, fat=.75, height=1.67, suit='male_casualsuit05', top=OLIVE, bottom=GREY, shoes='toigo_ankle_boots_male', vest=None, helmet=(30, 90, 190), hair='short04', skin='old_asian_male'),
    4: dict(race='caucasian', sex='male', old=.35, muscle=.7, fat=.2, height=1.88, suit='male_worksuit01', top=(228, 228, 224), bottom=NAVY, shoes='toigo_ankle_boots_male', vest=None, helmet=(235, 95, 25), hair='short01', skin='middleage_caucasian_male'),
    5: dict(race='african', sex='male', old=.1, muscle=.5, fat=-.3, height=1.81, suit='male_casualsuit01', top=KHAKI, bottom=KHAKI, shoes='shoes03', vest=LIME, helmet=(205, 40, 40), hair=None, skin='young_african_male'),
    6: dict(race='asian', sex='female', old=.6, muscle=.0, fat=.5, height=1.56, suit='male_casualsuit05', top=WINE, bottom=BLACK, shoes='shoes03', vest=ORANGE, helmet=(250, 200, 20), hair='bob01', skin='middleage_asian_female'),
    7: dict(race='asian', sex='male', old=.05, muscle=-.4, fat=-.6, height=1.70, suit='male_worksuit01', top=BLACK, bottom=KHAKI, shoes='shoes03', vest=ORANGE, helmet=(245, 245, 245), hair='short01', skin='young_asian_male'),
    8: dict(race='caucasian', sex='female', old=.2, muscle=.2, fat=.1, height=1.72, suit='male_casualsuit01', top=NAVY, bottom=NAVY, shoes='toigo_ankle_boots_male', vest=LIME, helmet=(40, 150, 90), hair='braid01', skin='young_caucasian_female'),
}
SIDE = {'L': 'Left', 'R': 'Right'}


# ---------------------------------------------------------------- 파일 읽기
def read_obj(path):
    v, vt, faces, group = [], [], [], ''
    with open(path, errors='ignore') as f:
        for ln in f:
            p = ln.split()
            if not p:
                continue
            if p[0] == 'v':
                v.append([float(q) for q in p[1:4]])
            elif p[0] == 'vt':
                vt.append([float(q) for q in p[1:3]])
            elif p[0] == 'g':
                group = p[1] if len(p) > 1 else ''
            elif p[0] == 'f':
                c = [(q.split('/') + [''])[:2] for q in p[1:]]
                faces.append((group, [int(a) - 1 for a, _ in c], [int(b) - 1 if b else 0 for _, b in c]))
    return np.array(v), np.array(vt) if vt else np.zeros((1, 2)), faces


def read_clothes(d):
    """mhclo: 옷 꼭짓점을 몸 꼭짓점 3개 + 떨어진 거리로 적은 파일."""
    path = glob.glob(os.path.join(d, '*.mhclo'))[0]
    ref, w, off, scale, dele, mode, obj = [], [], [], {}, set(), '', None
    with open(path, errors='ignore') as f:
        for ln in f:
            p = ln.split('#')[0].split()
            if not p:
                continue
            if p[0] in ('x_scale', 'y_scale', 'z_scale'):
                scale[p[0][0]] = (int(p[1]), int(p[2]), float(p[3]))
            elif p[0] == 'obj_file':
                obj = os.path.join(d, p[1])
            elif p[0] in ('verts', 'delete_verts', 'weights'):
                mode = p[0]
            elif mode == 'verts' and p[0].lstrip('-').isdigit():
                if len(p) >= 9:
                    ref.append([int(q) for q in p[:3]])
                    w.append([float(q) for q in p[3:6]])
                    off.append([float(q) for q in p[6:9]])
                else:
                    ref.append([int(p[0])] * 3)
                    w.append([1, 0, 0])
                    off.append([0, 0, 0])
            elif mode == 'delete_verts':
                q = ' '.join(p).replace(' - ', '-').split()
                for s in q:
                    if s.replace('-', '').isdigit():
                        a, _, b = s.partition('-')
                        dele.update(range(int(a), int(b or a) + 1))
    tex = None
    for m in glob.glob(os.path.join(d, '*.mhmat')):
        with open(m, errors='ignore') as f:
            for ln in f:
                if ln.startswith('diffuseTexture'):
                    tex = os.path.join(d, ln.split(None, 1)[1].strip())
    return dict(ref=np.array(ref), w=np.array(w), off=np.array(off), scale=scale, dele=dele, obj=read_obj(obj), tex=tex,
                ao=next(iter(glob.glob(os.path.join(d, '*_ao.png'))), None))


def fit(c, body):
    s = np.array([abs(body[c['scale'][k][0], i] - body[c['scale'][k][1], i]) / c['scale'][k][2] if k in c['scale'] else 1.0
                  for i, k in enumerate('xyz')])
    return (body[c['ref']] * c['w'][:, :, None]).sum(1) + c['off'] * s


# ---------------------------------------------------------------- 몸 만들기
class Maker:
    def __init__(self, mh, assets):
        self.d = os.path.join(mh, 'makehuman', 'data')
        self.assets = assets
        self.base, self.uv, self.faces = read_obj(os.path.join(self.d, '3dobjs', 'base.obj'))
        with open(os.path.join(self.d, 'rigs', 'default.mhskel')) as f:
            self.skel = json.load(f)
        with open(os.path.join(self.d, 'rigs', 'default_weights.mhw')) as f:
            raw = json.load(f)['weights']
        meshes = glob.glob(os.path.expanduser('~/.gz/fuel/**/mingfei/models/actor/**/walk.dae'), recursive=True)
        self.anim = {k: self.read_anim(os.path.join(os.path.dirname(meshes[0]), k + '.dae')) for k in ('walk', 'stand', 'run')}
        self.joints = self.anim['walk']['order']
        self.W = np.zeros((len(self.base), len(self.joints)))
        for b, vw in raw.items():
            j = self.joints.index(self.bone(b))
            for i, w in vw:
                self.W[i, j] += w
        self.W /= np.maximum(self.W.sum(1, keepdims=True), 1e-9)

    @staticmethod
    def bone(b):
        n, _, s = b.partition('.')
        S = SIDE.get(s, '')
        for keys, to in ((('root', 'pelvis'), 'Hips'), (('spine05', 'spine04'), 'LowerBack'), (('spine03',), 'Spine'), (('spine', 'breast'), 'Spine1'),
                         (('clavicle', 'shoulder'), S + 'Shoulder'), (('upperarm',), S + 'Arm'), (('lowerarm',), S + 'ForeArm'),
                         (('wrist', 'metacarpal', 'finger'), S + 'Hand'), (('upperleg',), S + 'UpLeg'), (('lowerleg',), S + 'Leg'),
                         (('foot',), S + 'Foot'), (('toe',), S + 'ToeBase'), (('neck01',), 'Neck'), (('neck',), 'Neck1')):
            if any(n.startswith(k) for k in keys):
                return to
        return 'Head'

    @staticmethod
    def read_anim(path):
        ns = '{http://www.collada.org/2005/11/COLLADASchema}'
        root = ET.parse(path).getroot()
        ids = {e.get('id'): e for e in root.iter() if e.get('id')}
        nums = lambda i: np.array(ids[i.lstrip('#')].find(ns + 'float_array').text.split(), float)      # noqa: E731
        order, parent, rest = [], {}, {}

        def walk(node, p):
            for c in node.findall(ns + 'node'):
                if c.get('type') == 'JOINT':
                    n = c.get('sid')
                    order.append(n)
                    parent[n], rest[n] = p, np.array(c.find(ns + 'matrix').text.split(), float).reshape(4, 4)
                    walk(c, n)
                else:
                    walk(c, p)
        for vs in root.iter(ns + 'visual_scene'):
            walk(vs, None)
        keys, times = {}, None
        for ch in root.iter(ns + 'channel'):
            inp = {i.get('semantic'): i.get('source') for i in ids[ch.get('source').lstrip('#')].findall(ns + 'input')}
            times = nums(inp['INPUT'])
            keys[ch.get('target').split('/')[0]] = nums(inp['OUTPUT']).reshape(-1, 4, 4)
        bind = {}
        for n in order:
            bind[n] = rest[n] if parent[n] is None else bind[parent[n]] @ rest[n]
        return dict(order=order, parent=parent, rest=rest, keys=keys, times=times, bind=bind)

    def target(self, *path):
        f = os.path.join(self.d, 'targets', *path) + '.target'
        d = np.zeros_like(self.base)
        with open(f) as fh:
            for ln in fh:
                p = ln.split()
                if len(p) == 4 and p[0].isdigit():
                    d[int(p[0])] = [float(q) for q in p[1:]]
        return d

    def body(self, c):
        v, sex = self.base.copy(), c['sex']
        axis = lambda x, lo, hi: [(n, w) for n, w in ((lo, max(-x, 0)), ('average' + lo[3:], 1 - abs(x)), (hi, max(x, 0))) if w > 0]      # noqa: E731
        tall = np.clip((c['height'] - (1.74 if sex == 'male' else 1.62)) / 0.25, -1, 1)
        for age, wa in (('young', 1 - c['old']), ('old', c['old'])):
            v += wa * self.target('macrodetails', f"{c['race']}-{sex}-{age}")
            for m, wm in axis(c['muscle'], 'minmuscle', 'maxmuscle'):
                for f, wf in axis(c['fat'], 'minweight', 'maxweight'):
                    v += wa * wm * wf * self.target('macrodetails', f'universal-{sex}-{age}-{m}-{f}')
                    h = 'maxheight' if tall > 0 else 'minheight'
                    v += wa * wm * wf * abs(tall) * self.target('macrodetails', 'height', f'{sex}-{age}-{m}-{f}-{h}')
        b = v[sorted({i for g, f, _ in self.faces if g == 'body' for i in f})]
        return v * (c['height'] * 10 / (b[:, 1].max() - b[:, 1].min()))

    def find(self, kind, name):
        return glob.glob(os.path.join(self.assets, '*', kind, name))[0]


def to_ros(v):
    return np.stack([v[:, 2], v[:, 0], v[:, 1]], 1) * 0.1             # MakeHuman(왼쪽 x, 위 y, 앞 z, 0.1 m) → 앞 x, 왼쪽 y, 위 z


def turn(a, b):
    """방향 a를 b로 옮기는 가장 작은 회전."""
    a, b = a / np.linalg.norm(a), b / np.linalg.norm(b)
    k, c = np.cross(a, b), float(a @ b)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + K + K @ K / (1 + c)


def rig(mk, v):
    """새 몸에 맞춘 뼈 자세(bind) {이름: 4×4}. 기준 동작의 뼈 방향이 새 뼈 방향과 맞도록 회전을 고침."""
    old, J = mk.anim['walk']['bind'], mk.skel['joints']
    head = lambda b: to_ros(v[J[mk.skel['bones'][b]['head']]].mean(0)[None])[0]                  # noqa: E731
    P = {}
    for s, S in SIDE.items():
        for n, b in (('UpLeg', 'upperleg01'), ('Leg', 'lowerleg01'), ('Foot', 'foot'), ('ToeBase', 'toe2-1'), ('Arm', 'upperarm01'),
                     ('ForeArm', 'lowerarm01'), ('Hand', 'wrist')):
            P[S + n] = head(f'{b}.{s}')
    leg = np.linalg.norm(P['LeftUpLeg'] - P['LeftLeg']) / 0.436
    P['Hips'] = (P['LeftUpLeg'] + P['RightUpLeg']) / 2 + np.array([-0.045, 0, 0.11]) * leg
    for n in ('LHipJoint', 'RHipJoint', 'LowerBack'):
        P[n] = P['Hips']
    up = ((P['LeftArm'] + P['RightArm']) / 2 - P['Hips'])[2] / 0.322
    for n in ('Spine', 'Spine1', 'Neck', 'LeftShoulder', 'RightShoulder'):
        P[n] = P['Hips'] + up * old[n][:3, 3] * [1, 0, 1]
    P['Neck1'], P['Head'] = head('neck02'), head('head')
    for S in SIDE.values():
        for n in ('FingerBase', 'HandIndex1'):
            P[S + n] = P[S + 'Hand']
        P[S[0] + 'Thumb'] = P[S + 'Hand']
    next_bone = {S + a: S + b for S in SIDE.values() for a, b in (('UpLeg', 'Leg'), ('Leg', 'Foot'), ('Shoulder', 'Arm'), ('Arm', 'ForeArm'), ('ForeArm', 'Hand'))}
    next_bone.update(LHipJoint='LeftUpLeg', RHipJoint='RightUpLeg', LowerBack='Spine', Spine='Spine1', Neck='Neck1', Neck1='Head')
    B, D = {}, {}
    for n in mk.joints:
        if n in next_bone:
            D[n] = turn(old[next_bone[n]][:3, 3] - old[n][:3, 3], P[next_bone[n]] - P[n])
        elif any(k in n for k in ('Hand', 'Finger', 'Thumb')):
            D[n] = D[('Left' if n[0] == 'L' else 'Right') + 'ForeArm']
        else:
            D[n] = np.eye(3)
        B[n] = np.eye(4)
        B[n][:3, :3], B[n][:3, 3] = D[n] @ old[n][:3, :3], P[n]
    return B


# ---------------------------------------------------------------- 옷·조끼·안전모
def normals(v, tris):
    n = np.zeros_like(v)
    f = np.cross(v[tris[:, 1]] - v[tris[:, 0]], v[tris[:, 2]] - v[tris[:, 0]])
    for k in range(3):
        np.add.at(n, tris[:, k], f)
    return n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)


def triangles(faces, uvs=True):
    t, u = [], []
    for _, f, c in faces:
        for k in range(1, len(f) - 1):
            t.append((f[0], f[k], f[k + 1]))
            u.append((c[0], c[k], c[k + 1]))
    return np.array(t), np.array(u)


def tint(path, ao, color, size=1024):
    """옷 무늬(주름·박음질)는 남기고 색만 바꿈."""
    im = Image.open(path).convert('RGBA').resize((size, size), Image.LANCZOS)
    g = np.asarray(im.convert('RGB').convert('L'), float)
    a = np.asarray(im)[:, :, 3] > 128
    m = np.median(g[a]) if a.any() else 128
    g = np.clip(0.55 + 0.45 * g / max(m, 1), 0.25, 1.35)
    if ao:
        g *= 0.35 + 0.65 * np.asarray(Image.open(ao).convert('L').resize((size, size), Image.LANCZOS), float) / 255
    return Image.fromarray(np.clip(g[:, :, None] * np.array(color), 0, 255).astype(np.uint8))


FONT = next((f for f in ('/mnt/c/Windows/Fonts/malgunbd.ttf', '/usr/share/fonts/truetype/nanum/NanumGothicBold.ttf') if os.path.exists(f)), None)


def vest_image(color):
    """왼쪽 반 = 앞, 오른쪽 반 = 뒤. 세로 = 아랫단~어깨."""
    im = Image.new('RGB', (1024, 512), color)
    d = ImageDraw.Draw(im)
    dark = tuple(int(q * 0.72) for q in color)
    for x0 in (0, 512):
        for y in (285, 395):                                             # 가로 반사띠 2줄
            d.rectangle([x0, y - 8, x0 + 511, y + 52], fill=dark)
            d.rectangle([x0, y, x0 + 511, y + 44], fill=(222, 226, 228))
        for x in (118, 350):                                             # 어깨 반사띠
            d.rectangle([x0 + x - 7, 0, x0 + x + 51, 285], fill=dark)
            d.rectangle([x0 + x, 0, x0 + x + 44, 285], fill=(222, 226, 228))
    d.rectangle([250, 0, 262, 511], fill=(40, 42, 46))                    # 앞 지퍼
    if FONT:
        f = ImageFont.truetype(FONT, 62)
        d.text((512 + 256 - d.textlength('안전', font=f) / 2, 130), '안전', font=f, fill=(35, 40, 45))
    return im


def helmet_image(color):
    im = Image.new('RGB', (512, 256), color)
    d = ImageDraw.Draw(im)                                                # 왼쪽 반 = 앞면 표시, 오른쪽 반 = 민무늬
    ink = (25, 120, 70) if sum(color) > 420 else (245, 245, 245)
    d.rectangle([116, 92, 140, 164], fill=ink)
    d.rectangle([92, 116, 164, 140], fill=ink)
    if FONT:
        f = ImageFont.truetype(FONT, 34)
        d.text((128 - d.textlength('안전제일', font=f) / 2, 172), '안전제일', font=f, fill=ink)
    return im


def clip(p, t, w, field):
    """field ≥ 0인 쪽만 남기고 삼각형을 선으로 반듯하게 자름."""
    p, w, f, out, new = list(p), list(w), list(field), [], {}

    def cut(a, b):
        k = (min(a, b), max(a, b))
        if k not in new:
            s = f[k[0]] / (f[k[0]] - f[k[1]])
            p.append(p[k[0]] * (1 - s) + p[k[1]] * s)
            w.append(w[k[0]] * (1 - s) + w[k[1]] * s)
            f.append(0.0)
            new[k] = len(p) - 1
        return new[k]
    for tri in t:
        q = []
        for i in range(3):
            a, b = tri[i], tri[(i + 1) % 3]
            if f[a] >= 0:
                q.append(a)
            if (f[a] >= 0) != (f[b] >= 0):
                q.append(cut(a, b))
        out += [(q[0], q[k], q[k + 1]) for k in range(1, len(q) - 1)]
    t = np.array(out)
    ids = np.unique(t)
    back = np.zeros(len(p), int)
    back[ids] = np.arange(len(ids))
    return np.array(p)[ids], back[t], np.array(w)[ids]


def make_vest(mk, v, outer, B):
    """몸에 붙는 보조 면(helper-tights)에서 몸통만 잘라 내, 입은 옷보다 바깥으로 부풀림."""
    P = to_ros(v)
    sh = (B['LeftArm'][:3, 3] + B['RightArm'][:3, 3]) / 2
    ay = abs(B['LeftArm'][1, 3])
    t, _ = triangles([q for q in mk.faces if q[0] == 'helper-tights'])
    ids = np.unique(t)
    back = np.zeros(len(P), int)
    back[ids] = np.arange(len(ids))
    p, t, w = P[ids], back[t], mk.W[ids]
    col = lambda *names: w[:, [mk.joints.index(S + n) for S in SIDE.values() for n in names]].sum(1)      # noqa: E731
    for k in range(4):
        z, y = p[:, 2], np.abs(p[:, 1])
        f = (z - (B['Hips'][2, 3] - 0.10), 0.14 - col('Arm', 'ForeArm', 'Hand') + 0.3 * np.clip((z - sh[2]) / 0.03, 0, 1),
             ay * (0.80 + 0.12 * np.clip((sh[2] - 0.07 - z) / 0.08, 0, 1) + 0.5 * np.clip((sh[2] - 0.18 - z) / 0.08, 0, 1)) - y,                             # 어깨 위는 좁게, 겨드랑이 아래는 옆구리까지
             np.maximum(np.hypot(p[:, 0] - sh[0], p[:, 1]) - 0.092, sh[2] + 0.0 - z - 2.2 * np.clip(0.10 - y, 0, 1) * (p[:, 0] > sh[0])))[k]   # 목둘레, 앞은 조금 파임
        p, t, w = clip(p, t, w, f)
    for S in SIDE.values():                                                # 팔을 움직여도 조끼가 벌어지지 않게
        a, b = mk.joints.index(S + 'Arm'), mk.joints.index(S + 'Shoulder')
        w[:, b] += w[:, a]
        w[:, a] = 0
    w /= w.sum(1, keepdims=True)
    n = normals(p, t)
    nb = [set() for _ in p]
    for a, b, c in t:
        nb[a] |= {b, c}
        nb[b] |= {a, c}
        nb[c] |= {a, b}
    nb = [list(q) for q in nb]
    for _ in range(6):
        n = np.array([n[k] + n[nb[k]].sum(0) for k in range(len(p))])
        n /= np.linalg.norm(n, axis=1, keepdims=True)
    push = np.full(len(p), 0.012)
    for k in range(len(p)):
        d = outer - p[k]
        h = d @ n[k]
        h = h[(np.linalg.norm(d - h[:, None] * n[k], axis=1) < 0.03) & (h > -0.05) & (h < 0.08)]
        if len(h):
            push[k] = max(0.012, np.percentile(h, 90) + 0.010)
    for i in range(10):                                                    # 먼저 넓히고(3번) 그다음 고르게
        push = np.array([(max if i < 3 else (lambda a, b: 0.4 * a + 0.6 * b))(push[k], np.mean(push[nb[k]])) for k in range(len(p))])
    p += n * push[:, None]
    fn = np.cross(p[t[:, 1]] - p[t[:, 0]], p[t[:, 2]] - p[t[:, 0]])
    z0, z1, yw = p[:, 2].min(), p[:, 2].max(), np.abs(p[:, 1]).max()
    uv = np.zeros((len(t), 3, 2))
    for k in range(3):
        u = 0.5 + p[t[:, k], 1] / (2 * yw)                                 # 앞에서 본 왼쪽→오른쪽
        front = fn[:, 0] >= 0
        uv[:, k, 0] = np.where(front, 0.5 * np.clip(u, 0.01, 0.99), 0.5 + 0.5 * np.clip(1 - u, 0.01, 0.99))
        uv[:, k, 1] = np.clip((p[t[:, k], 2] - z0) / (z1 - z0), 0.01, 0.99)
    both = np.r_[t, t[:, ::-1]]                                           # 안쪽 면도 보이게
    return p, both, np.r_[uv, uv[:, ::-1]], w


def make_helmet(mk, v, B):
    """머리 크기에 맞춘 안전모: 둥근 몸통 + 가운데 줄 + 챙."""
    ids = sorted({i for g, f, _ in mk.faces if g == 'body' for i in f})
    P = to_ros(v)[ids]
    P = P[mk.W[ids][:, mk.joints.index('Head')] > 0.9]
    top = P[:, 2].max()
    ring = P[(P[:, 2] > top - 0.085) & (P[:, 2] < top - 0.045)]
    cx = (ring[:, 0].max() + ring[:, 0].min()) / 2
    a, b = (ring[:, 0].max() - ring[:, 0].min()) / 2 + 0.017, (ring[:, 1].max() - ring[:, 1].min()) / 2 + 0.017
    rim, h = top - 0.066, 0.066 + 0.032
    N, M = 48, 12
    p, t, uv = [], [], []
    for i in range(M + 1):                                                # 몸통: 아래(i=0)에서 꼭대기로
        s = i / M
        r, z = np.cos(s * np.pi / 2) ** 0.62, np.sin(s * np.pi / 2) ** 0.95
        for k in range(N):
            th = 2 * np.pi * k / N
            x, y = np.cos(th), np.sin(th)
            ridge = 0.007 * np.exp(-((b * r * y) / 0.016) ** 4) * min(1, 3 * s)      # 앞뒤로 지나는 줄
            p.append((cx + (a * r + ridge * abs(x)) * x, b * r * y, rim + h * z + ridge * s))
    for i in range(M):
        for k in range(N):
            q = [i * N + k, i * N + (k + 1) % N, (i + 1) * N + (k + 1) % N, (i + 1) * N + k]
            t += [(q[0], q[1], q[2]), (q[0], q[2], q[3])]
    base = len(p)
    for k in range(N):                                                    # 챙: 앞으로 5 cm, 옆·뒤는 1 cm
        th = 2 * np.pi * k / N
        x, y = np.cos(th), np.sin(th)
        out = 0.010 + 0.042 * max(0, x) ** 1.6
        for dx, dz in ((0.0, 0.004), (out, -0.002 - 0.10 * out), (out, -0.007 - 0.10 * out), (-0.004, -0.004)):
            p.append((cx + (a + dx) * x, (b + dx) * y, rim + dz))
    for k in range(N):
        m = (k + 1) % N
        for j in range(3):
            q = [base + 4 * k + j, base + 4 * k + j + 1, base + 4 * m + j + 1, base + 4 * m + j]
            t += [(q[0], q[1], q[2]), (q[0], q[2], q[3])]
    p, t = np.array(p), np.array(t)
    for f in t:
        c = p[f].mean(0)
        front = c[0] > cx + 0.3 * a and abs(c[1]) < 0.062 and c[2] > rim + 0.008
        uv.append([(0.25 + q[1] / 0.28, (q[2] - rim - 0.002) / 0.098 * 0.66 + 0.14) if front else (0.75, 0.5) for q in p[f]])
    w = np.zeros((len(p), len(mk.joints)))
    w[:, mk.joints.index('Head')] = 1
    return p, t, np.array(uv), w, rim


def paint_brows(mk, img, body_uv, v, assets):
    """눈썹을 피부 그림에 칠함 (피부 그림에는 눈썹이 없음)."""
    c = read_clothes(glob.glob(os.path.join(assets, '*', 'eyebrows', 'eyebrow001'))[0])
    brow = np.asarray(Image.open(c['tex']).convert('RGBA').resize((512, 512)), np.uint8)
    S = img.shape[0]
    dst = np.array([(body_uv[r] * w[:, None]).sum(0) for r, w in zip(c['ref'], c['w'])])
    t, u = triangles(c['obj'][2])
    layer, alpha = np.zeros_like(img, float), np.zeros((S, S))
    for a, b in zip(t, u):
        s = (c['obj'][1][b] * [1, -1] + [0, 1]) * 512
        q = (dst[a] * [1, -1] + [0, 1]) * S
        if np.ptp(q, 0).max() > S / 8 or abs(np.linalg.det(np.c_[s, np.ones(3)])) < 1e-6:
            continue
        A = cv2.getAffineTransform(s.astype(np.float32), q.astype(np.float32))
        m = np.zeros((S, S), np.uint8)
        cv2.fillConvexPoly(m, np.round(q).astype(int), 1)
        wr = cv2.warpAffine(brow, A, (S, S))
        k = m > 0
        layer[k], alpha[k] = wr[k][:, :3] * 0.45, np.maximum(alpha[k], wr[k][:, 3] / 255)
    return (img * (1 - alpha[:, :, None]) + layer * alpha[:, :, None]).astype(np.uint8)


# ---------------------------------------------------------------- 저장
def fmt(a, n=5):
    return ' '.join(f'{q:.{n}g}' for q in np.asarray(a).ravel())


def write_dae(path, mk, B, anim, parts, mats):
    """parts = [(재질, 꼭짓점, 삼각형, uv (T,3,2), 가중치)], mats = {재질: 그림 파일}."""
    an, J = mk.anim[anim], mk.joints
    o = ['<?xml version="1.0" encoding="utf-8"?>\n<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">\n'
         '<asset><contributor><authoring_tool>make_workers.py</authoring_tool></contributor><created>2026-12-11T00:00:00</created>'
         '<modified>2026-12-11T00:00:00</modified><unit name="meter" meter="1"/><up_axis>Z_UP</up_axis></asset>\n<library_images>']
    o += [f'<image id="{m}-img" name="{m}-img"><init_from>{t}</init_from></image>' for m, t in mats.items()]
    o.append('</library_images>\n<library_effects>')
    for m in mats:
        o.append(f'<effect id="{m}-fx"><profile_COMMON><newparam sid="{m}-sf"><surface type="2D"><init_from>{m}-img</init_from></surface></newparam>'
                 f'<newparam sid="{m}-sp"><sampler2D><source>{m}-sf</source></sampler2D></newparam><technique sid="common"><phong>'
                 f'<emission><color>0 0 0 1</color></emission><ambient><color>1 1 1 1</color></ambient>'
                 f'<diffuse><texture texture="{m}-sp" texcoord="UVTex"/></diffuse><specular><color>0.05 0.05 0.05 1</color></specular>'
                 f'<shininess><float>10</float></shininess></phong></technique></profile_COMMON></effect>')
    o.append('</library_effects>\n<library_materials>')
    o += [f'<material id="{m}-mat" name="{m}-mat"><instance_effect url="#{m}-fx"/></material>' for m in mats]
    o.append('</library_materials>\n<library_geometries><geometry id="body" name="body"><mesh>')
    V = np.vstack([p[1] for p in parts])
    nrm, uvs, polys, base, nuv = [], [], [], 0, 0
    for m, v, t, uv, _ in parts:
        nrm.append(normals(v, t) if m != 'vest' else np.r_[normals(v, t[:len(t) // 2])])
        one, idx = np.unique(np.round(uv.reshape(-1, 2), 4), axis=0, return_inverse=True)
        idx = idx.reshape(-1, 3) + nuv
        polys.append(f'<triangles material="{m}" count="{len(t)}"><input semantic="VERTEX" source="#body-vtx" offset="0"/>'
                     '<input semantic="NORMAL" source="#body-nrm" offset="1"/><input semantic="TEXCOORD" source="#body-uv" offset="2" set="0"/><p>'
                     + ' '.join(map(str, np.stack([t + base, t + base, idx], 2).ravel())) + '</p></triangles>')
        uvs.append(one)
        base, nuv = base + len(v), nuv + len(one)
    for i, a, names in (('body-pos', V, 'XYZ'), ('body-nrm', np.vstack(nrm), 'XYZ'), ('body-uv', np.vstack(uvs), 'ST')):
        o.append(f'<source id="{i}"><float_array id="{i}-array" count="{a.size}">{fmt(a, 5 if i == "body-pos" else 3 if i == "body-nrm" else 4)}</float_array><technique_common>'
                 f'<accessor source="#{i}-array" count="{len(a)}" stride="{a.shape[1]}">'
                 + ''.join(f'<param name="{c}" type="float"/>' for c in names) + '</accessor></technique_common></source>')
    o.append('<vertices id="body-vtx"><input semantic="POSITION" source="#body-pos"/></vertices>' + '\n'.join(polys) + '</mesh></geometry></library_geometries>\n<library_animations>')
    R = {n: B[n][:3, :3] for n in J}
    T = {n: (B[n][:3, 3] if an['parent'][n] is None else R[an['parent'][n]].T @ (B[n][:3, 3] - B[an['parent'][n]][:3, 3])) for n in J}
    for n in J:
        k = an['keys'][n].copy()
        k[:, :3, 3] = T[n] if n != 'Hips' else 0
        c = len(k)
        o.append(f'<animation id="{n}_pose"><source id="{n}-in"><float_array id="{n}-in-array" count="{c}">{fmt(an["times"], 7)}</float_array><technique_common>'
                 f'<accessor source="#{n}-in-array" count="{c}" stride="1"><param name="TIME" type="float"/></accessor></technique_common></source>'
                 f'<source id="{n}-out"><float_array id="{n}-out-array" count="{16 * c}">{fmt(k, 6)}</float_array><technique_common>'
                 f'<accessor source="#{n}-out-array" count="{c}" stride="16"><param name="TRANSFORM" type="float4x4"/></accessor></technique_common></source>'
                 f'<source id="{n}-ip"><Name_array id="{n}-ip-array" count="{c}">{" ".join(["LINEAR"] * c)}</Name_array><technique_common>'
                 f'<accessor source="#{n}-ip-array" count="{c}" stride="1"><param name="INTERPOLATION" type="name"/></accessor></technique_common></source>'
                 f'<sampler id="{n}-smp"><input semantic="INPUT" source="#{n}-in"/><input semantic="OUTPUT" source="#{n}-out"/>'
                 f'<input semantic="INTERPOLATION" source="#{n}-ip"/></sampler><channel source="#{n}-smp" target="{n}/transform"/></animation>')
    o.append('</library_animations>\n<library_controllers><controller id="rig-skin" name="rig"><skin source="#body">'
             '<bind_shape_matrix>1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1</bind_shape_matrix>'
             f'<source id="sk-j"><Name_array id="sk-j-array" count="{len(J)}">{" ".join(J)}</Name_array><technique_common><accessor source="#sk-j-array" '
             f'count="{len(J)}" stride="1"><param name="JOINT" type="name"/></accessor></technique_common></source>')
    inv = np.stack([np.linalg.inv(B[n]) for n in J])
    o.append(f'<source id="sk-b"><float_array id="sk-b-array" count="{inv.size}">{fmt(inv, 7)}</float_array><technique_common><accessor source="#sk-b-array" '
             f'count="{len(J)}" stride="16"><param name="TRANSFORM" type="float4x4"/></accessor></technique_common></source>')
    W = np.vstack([p[4] for p in parts])
    cnt, vw, ws = [], [], []
    for r in W:
        j = np.argsort(-r)[:4]
        j = j[r[j] > 0.01]
        q = r[j] / r[j].sum()
        cnt.append(len(j))
        for a, b in zip(j, q):
            vw += [a, len(ws)]
            ws.append(b)
    o.append(f'<source id="sk-w"><float_array id="sk-w-array" count="{len(ws)}">{fmt(ws, 4)}</float_array><technique_common><accessor source="#sk-w-array" '
             f'count="{len(ws)}" stride="1"><param name="WEIGHT" type="float"/></accessor></technique_common></source>'
             '<joints><input semantic="JOINT" source="#sk-j"/><input semantic="INV_BIND_MATRIX" source="#sk-b"/></joints>'
             f'<vertex_weights count="{len(W)}"><input semantic="JOINT" source="#sk-j" offset="0"/><input semantic="WEIGHT" source="#sk-w" offset="1"/>'
             f'<vcount>{" ".join(map(str, cnt))}</vcount><v>{" ".join(map(str, vw))}</v></vertex_weights></skin></controller></library_controllers>\n'
             '<library_visual_scenes><visual_scene id="Scene" name="Scene"><node id="rig" name="rig" type="NODE">')
    kids = {n: [c for c in J if an['parent'][c] == n] for n in J}

    def node(n):
        M = np.eye(4)
        p = an['parent'][n]
        M[:3, :3], M[:3, 3] = (R[n] if p is None else R[p].T @ R[n]), T[n] if p is not None else 0
        return f'<node id="{n}" name="{n}" sid="{n}" type="JOINT"><matrix sid="transform">{fmt(M, 7)}</matrix>' + ''.join(map(node, kids[n])) + '</node>'
    o.append(node('Hips') + '</node><node id="mesh" name="mesh" type="NODE"><instance_controller url="#rig-skin"><skeleton>#Hips</skeleton><bind_material><technique_common>')
    o += [f'<instance_material symbol="{m}" target="#{m}-mat"><bind_vertex_input semantic="UVTex" input_semantic="TEXCOORD" input_set="0"/></instance_material>' for m in mats]
    o.append('</technique_common></bind_material></instance_controller></node></visual_scene></library_visual_scenes>\n<scene><instance_visual_scene url="#Scene"/></scene></COLLADA>\n')
    with open(path, 'w') as f:
        f.write('\n'.join(o))


def hip_heights(mk, B, parts):
    """동작마다 발이 바닥에 닿는 엉덩이 높이. Gazebo는 엉덩이의 위아래 움직임을 버리므로 한 걸음 동안의 가운데값을 쓴다."""
    V, W = np.vstack([p[1] for p in parts]), np.vstack([p[4] for p in parts])
    low = V[:, 2] < np.percentile(V[:, 2], 25)
    V, W, out = np.c_[V[low], np.ones(low.sum())], W[low], {}
    for name, an in mk.anim.items():
        z = []
        for i in range(0, len(an['times']), 6):
            G = {}
            for n in mk.joints:
                p = an['parent'][n]
                if p is None:
                    G[n] = B[n]
                    continue
                M = np.eye(4)
                M[:3, :3], M[:3, 3] = an['keys'][n][i][:3, :3], B[p][:3, :3].T @ (B[n][:3, 3] - B[p][:3, 3])
                G[n] = G[p] @ M
            z.append(min((sum(W[:, j, None] * (V @ (G[n] @ np.linalg.inv(B[n])).T) for j, n in enumerate(mk.joints)))[:, 2]))
        out[name] = round(-float(np.median(z)), 3)
    return out


def build(mk, num, c):
    d = os.path.join(OUT, f'worker_{num}')
    os.makedirs(d, exist_ok=True)
    v = mk.body(c)
    B = rig(mk, v)
    org = B['Hips'][:3, 3].copy()                                          # 원점 = 엉덩이
    suit, shoes = read_clothes(mk.find('clothes', c['suit'])), read_clothes(mk.find('clothes', c['shoes']))
    parts, dele = [], suit['dele'] | shoes['dele']
    img = lambda n: f'w{num}_{n}.jpg'       # 사람마다 이름이 달라야 함 (Gazebo가 그림을 파일 이름으로 기억)   # noqa: E731
    mats = {}

    def add(name, p, t, uv, w, image):
        parts.append((name, p - org, t, uv, w))
        mats[name] = img(name)
        (image if isinstance(image, Image.Image) else Image.fromarray(image)).convert('RGB').save(os.path.join(d, img(name)), quality=90)

    def compact(p, t, u, vt, w):
        ids = np.unique(t)
        back = np.zeros(len(p), int)
        back[ids] = np.arange(len(ids))
        return p[ids], back[t], vt[u], w[ids]
    # 몸 (옷에 덮인 부분은 뺌)
    P = to_ros(v)
    face = [f for f in mk.faces if f[0] == 'body' and not all(i in dele for i in f[1])]
    t, u = triangles(face)
    buv = np.zeros((len(v), 2))
    for _, f, uvi in mk.faces:
        buv[f] = mk.uv[uvi]
    for m in glob.glob(os.path.join(mk.find('skins', c['skin']), '*.mhmat')):
        with open(m, errors='ignore') as f:
            tex = next(ln.split(None, 1)[1].strip() for ln in f if ln.startswith('diffuseTexture'))
    skin = np.asarray(Image.open(os.path.join(mk.find('skins', c['skin']), tex)).convert('RGB').resize((2048, 2048), Image.LANCZOS))
    skin = cv2.resize(paint_brows(mk, skin, buv, v, mk.assets), (1024, 1024), interpolation=cv2.INTER_AREA)
    add('skin', *compact(P, t, u, mk.uv, mk.W), skin)

    def wear(cl):
        q = to_ros(fit(cl, v))
        tt, uu = triangles(cl['obj'][2])
        return q, tt, uu, cl['obj'][1], (mk.W[cl['ref']] * np.clip(cl['w'], 0, 1)[:, :, None]).sum(1)
    q, tt, uu, vt, w = wear(suit)
    w /= w.sum(1, keepdims=True)
    outer = q
    if c['suit'] == 'male_worksuit01':                                     # 멜빵 작업복: 안에 입은 티셔츠는 그림에서 흰 부분
        src = np.asarray(Image.open(suit['tex']).convert('RGB').resize((1024, 1024), Image.LANCZOS)).astype(int)
        blue = cv2.GaussianBlur(((src[:, :, 2] - src[:, :, 0]) > 25).astype(np.float32), (5, 5), 0)[:, :, None]
        im = np.asarray(tint(suit['tex'], suit['ao'], c['bottom'])) * blue + np.asarray(tint(suit['tex'], suit['ao'], tuple(int(x * .8) for x in c['top']))) * (1 - blue)
        add('suit', *compact(q, tt, uu, vt, w), im.astype(np.uint8))
    else:
        low = q[tt][:, :, 2].mean(1) < B['Hips'][2, 3]
        root = np.arange(len(q))                                          # 이어진 조각마다 번호 → 조각의 가운데 높이로 윗옷·바지를 나눔
        for _ in range(200):
            m = root[tt].min(1)
            new = root.copy()
            np.minimum.at(new, tt.ravel(), np.repeat(m, 3))
            new = new[new]
            if (new == root).all():
                break
            root = new
        piece = root[tt[:, 0]]
        if c['suit'] == 'male_casualsuit05':                              # 점퍼는 바지 위로 내려오므로 조각 단위로
            low = np.array([q[tt[piece == k]][:, :, 2].min() for k in np.unique(piece)])[np.unique(piece, return_inverse=True)[1]] < B['Hips'][2, 3] - 0.45
        for name, sel, col in (('top', ~low, c['top']), ('pants', low, c['bottom'])):
            add(name, *compact(q, tt[sel], uu[sel], vt, w), tint(suit['tex'], suit['ao'], col))
    q, tt, uu, vt, w = wear(shoes)
    add('shoes', *compact(q, tt, uu, vt, w / w.sum(1, keepdims=True)), Image.open(shoes['tex']).resize((512, 512), Image.LANCZOS) if c['shoes'] == 'shoes03' else tint(shoes['tex'], None, (70, 52, 38), 512))
    eyes = read_clothes(glob.glob(os.path.join(mk.assets, '*', 'eyes', 'low-poly'))[0])
    q, tt, uu, vt, w = wear(eyes)
    add('eyes', *compact(q, tt, uu, vt, w), Image.open(glob.glob(os.path.join(mk.assets, '*', 'eyes', 'materials', 'brown_eye.png'))[0]).resize((256, 256)))
    hp, ht, huv, hw, rim = make_helmet(mk, v, B)
    if c['hair']:                                                          # 안전모 안으로 들어갈 머리카락은 뺌
        h = read_clothes(mk.find('hair', c['hair']))
        q, tt, uu, vt, w = wear(h)
        fx = B['Head'][0, 3]
        sel = ((q[tt][:, :, 2] < rim + 0.001) & ((q[tt][:, :, 0] < fx + 0.075) | (np.abs(q[tt][:, :, 1]) > 0.06))).all(1)      # 얼굴 앞 머리도 뺌
        rgba = np.asarray(Image.open(h['tex']).convert('RGBA').resize((512, 512), Image.LANCZOS)).astype(float)
        hi = rgba[rgba[:, :, 3] > 200][:, :3].mean(0) if (rgba[:, :, 3] > 200).any() else np.array([40, 34, 30])
        tone = np.clip(rgba[:, :, :3].mean(2) / max(hi.mean(), 1), 0.4, 1.6)[:, :, None]
        col = np.array([38, 32, 30]) if c['race'] != 'caucasian' else np.array([112, 78, 46])
        if sel.any():
            add('hair', *compact(q, tt[sel], uu[sel], vt, w / np.maximum(w.sum(1, keepdims=True), 1e-9)), np.clip(tone * col, 0, 255).astype(np.uint8))
    if c['vest']:
        add('vest', *make_vest(mk, v, outer, B), vest_image(c['vest']))
    add('helmet', hp, ht, huv, hw, helmet_image(c['helmet']))
    B = {n: b.copy() for n, b in B.items()}
    for b in B.values():
        b[:3, 3] -= org
    tiny = [(parts[0][0], parts[0][1], parts[0][2][:1], parts[0][3][:1], parts[0][4])]
    tiny = [(m, p[t[0]], np.array([[0, 1, 2]]), u, w[t[0]]) for m, p, t, u, w in tiny]
    write_dae(os.path.join(d, 'walk.dae'), mk, B, 'walk', parts, mats)
    for a in ('stand', 'run'):                                             # 동작만 쓰는 파일: 겉면은 삼각형 하나
        write_dae(os.path.join(d, a + '.dae'), mk, B, a, tiny, {'skin': mats['skin']})
    # 얼굴 점 5개 (코, 눈 2, 귀 2): 처음 자세, 엉덩이 기준
    J = mk.skel['joints']
    eye = [to_ros(v[J[mk.skel['bones'][f'eye.{s}']['head']]].mean(0)[None])[0] for s in 'LR']
    hd = P[sorted({i for f in face for i in f[1]})]
    hd = hd[hd[:, 2] > B['Head'][2, 3] + org[2] - 0.02]
    mid = hd[(np.abs(hd[:, 1]) < 0.012) & (hd[:, 2] < eye[0][2]) & (hd[:, 2] > eye[0][2] - 0.07)]
    band = hd[(hd[:, 2] < eye[0][2] + 0.01) & (hd[:, 2] > eye[0][2] - 0.05)]
    front = [e + np.array([0.012, 0, 0]) for e in eye]
    pts = [mid[mid[:, 0].argmax()], *front, band[band[:, 1].argmax()], band[band[:, 1].argmin()]]
    info = dict(height=c['height'], sex=c['sex'], hip=hip_heights(mk, B, parts), face=[[round(float(x), 4) for x in p - org] for p in pts],
                verts=int(sum(len(p[1]) for p in parts)), tris=int(sum(len(p[2]) for p in parts)))
    with open(os.path.join(d, 'worker.json'), 'w') as f:
        json.dump(info, f, ensure_ascii=False)
    print(f"worker_{num}: {c['race']} {c['sex']} {c['height']} m, 꼭짓점 {info['verts']}, 삼각형 {info['tris']}, "
          f"엉덩이 높이 {info['hip']}", {p[0]: len(p[2]) for p in parts}, flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mh', required=True, help='makehuman 저장소 폴더')
    ap.add_argument('--assets', required=True, help='CC0 묶음을 푼 폴더')
    ap.add_argument('--only', type=int, nargs='*')
    a = ap.parse_args()
    mk = Maker(a.mh, a.assets)
    for n, c in WORKERS.items():
        if not a.only or n in a.only:
            build(mk, n, c)


if __name__ == '__main__':
    main()
