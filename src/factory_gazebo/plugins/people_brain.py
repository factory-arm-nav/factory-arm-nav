"""걷는 사람의 판단 (Gazebo와 무관한 순수 Python → 시뮬레이션 없이 시험 가능: scripts/people_test.py)

  길      : 통로·횡단보도·작업 구역의 지점들을 이은 그물에서 목적지를 무작위로 고르고, 그때마다 다른 길로 감.
            지점을 조금씩 비껴 지나고 방향을 천천히 틀어 곡선으로 걸음. 도착하면 잠깐 서서 일하다 다음 목적지로
  지게차  : 가만히 걸으면 부딪힐 것 같으면 0.3~0.7초 뒤 멈춰 서서 지게차를 봄 → 지나가면 다시 걸음.
            지게차가 먼저 멈춰 기다리면 1.5~3초 뒤 사람이 먼저 지나감 (서로 기다리며 멈춰 있지 않게)
  비켜주기: 지게차가 기다려 주면 0.4~1초 만에 빠른 걸음으로 먼저 지게차 길 옆으로 빠짐. 길 밖에 있던 사람은 들어서지 않고 지게차를 먼저 보냄.
            횡단보도 위에서는 쉬지 않음 (2026-12-16)
  시야    : 몸 방향 ±100° 안이거나 1.5 m 안(소리·기척)일 때만 지게차를 알아챔. 등지고 있으면 못 봄 (2026-12-11, D-126)
  경적    : 7 m 안에서 경적이 울리면 열에 아홉은 듣고 6초 동안 지게차를 의식함 (한눈팔던 사람도)
  사람끼리: 앞에 보이는 사람의 걸음을 2.5초 앞까지 내다보고, 몸 사이가 좁아질 것 같으면 미리 방향을 틀거나 속도를 줄임
            (마주 오면 서로 오른쪽으로). 서서 일하는 사람이 있는 지점은 들르지 않고 지나감
  한눈팔기: 사람마다 정해진 확률로, 이번 길은 지게차를 못 보고 걸음 → 코앞에서야 놀라 멈춤 = 긴급제동 상황
  쓰러짐  : fall()을 부르면 한 명이 지게차 앞 3~4.4 m로 걸어와 쓰러짐. rise()를 부르면 일어나 다시 걸음 (안 부르면 60초 뒤 일어남)
  돌발    : surprise()를 부르면 닿을 수 있는 사람이 달리는 지게차 앞으로 뛰어들었다가 놀라 멈춤
"""
import heapq
import math
import random
from types import SimpleNamespace

FRONT, BACK, HALF = 1.1, 0.5, 0.3        # 지게차 외곽 (Nav2 footprint) [m]
BODY = 0.25                              # 사람 반지름 [m]
SIGHT, SENSE = math.radians(100), 1.5    # 좌우로 보이는 각도, 안 보여도 기척으로 아는 거리 [m]
HORN_RANGE, HORN_TIME, HORN_HEAR = 7.0, 6.0, 0.9     # 경적이 들리는 거리 [m], 의식하는 시간 [s], 들을 확률
FALL_NEAR, FALL_FAR, FALL_VIEW = 3.0, 4.4, math.radians(28)      # 지게차에서 이 거리·이 각도 안에서만 쓰러짐 (카메라에 보이고 안 치일 자리)
FALL_DOWN, FALL_END, FALL_MAX = 1.5, 5.2, 60.0        # 다 누운 때, 다 일어선 때 (make_fall.py 동작 시각) [s], 가장 오래 누워 있는 시간 [s]
LANE, LANE_AHEAD = 1.3, 6.0             # 지게차 앞길로 치는 좌우 폭, 앞쪽 거리 [m]
HURRY = 1.55                             # 비켜 줄 때 걸음 [m/s]
CROSS = (-5.1, -3.9)                     # 횡단보도 x 범위 (config/zones.yaml)
PASS, TOUCH = 1.0, 0.7                   # 사람끼리 지나갈 때 두려는 중심 거리, 절대 더 다가가지 않는 거리 [m]
NODES = {
    'n1': (-8.8, 6.2), 'n2': (-6.5, 6.2), 'n3': (-4.5, 6.2), 'n4': (-1.5, 6.2), 'n5': (1.5, 6.2), 'n6': (4.6, 6.0),
    's1': (-8.8, -6.2), 's2': (-6.5, -6.2), 's3': (-4.5, -6.2), 's4': (-1.5, -6.2), 's5': (1.5, -6.2), 's6': (4.6, -6.0),
    'c1': (-4.5, 4.0), 'c2': (-4.5, 1.6), 'c3': (-4.5, -1.6), 'c4': (-4.5, -4.0),     # 횡단보도
    'w1': (-7.0, 3.4), 'w2': (-6.6, 0.4), 'w3': (-7.0, -2.6),                         # 출고장 앞
    'm1': (-2.6, 3.6), 'm2': (-2.6, -3.6),                                            # 분류 셀 서쪽
    'e1': (2.5, 4.3), 'e2': (2.4, 0.0), 'e3': (2.5, -4.3), 'e4': (5.0, 3.4), 'e5': (5.0, -4.0)}   # 동쪽
EDGES = ('n1-n2 n2-n3 n3-n4 n4-n5 n5-n6 s1-s2 s2-s3 s3-s4 s4-s5 s5-s6 n3-c1 c1-c2 c2-c3 c3-c4 c4-s3 '
         'w1-n2 w1-c1 w1-c2 w1-w2 w2-c2 w2-c3 w2-w3 w3-c3 w3-c4 w3-s2 m1-c1 m1-c2 m1-n4 m1-e1 m2-c4 m2-c3 m2-s4 m2-e3 '
         'e1-n5 e1-e4 e1-e2 e2-e3 e3-s5 e3-e5 e4-n6 e5-s6').split()
# 사람이 들어가지 않는 곳 (x0, x1, y0, y1): 벽 안쪽은 ROOM, 나머지는 world 파일의 구조물 + 분류 셀·팔레트·출고장
ROOM = (-9.7, 5.7, -7.7, 7.7)
BLOCKS = [(-9.5, -3.5, 7.0, 7.8), (1.5, 5.5, 7.0, 7.8), (-9.5, -3.5, -7.8, -7.0), (1.5, 5.5, -7.8, -7.0),
          (-6.2, -5.8, 4.8, 5.2), (-6.2, -5.8, -5.2, -4.8), (3.3, 3.7, 2.8, 3.2), (3.3, 3.7, -3.2, -2.8),
          (4.6, 6.0, -2.0, 1.0), (-9.9, -9.6, -4.4, -3.6), (-1.0, 1.35, -2.0, 2.6), (-8.65, -7.95, -1.85, 1.85)]


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def clearance(robot, px, py):
    """지게차 외곽과 사람 몸 사이 간격 [m]. robot = (x, y, yaw, v, w) 또는 None."""
    if robot is None:
        return 99.0
    dx, dy = px - robot[0], py - robot[1]
    c, s = math.cos(robot[2]), math.sin(robot[2])
    u, v = dx * c + dy * s, -dx * s + dy * c
    ox, oy = max(-BACK - u, 0.0, u - FRONT), max(abs(v) - HALF, 0.0)
    return math.hypot(ox, oy) - BODY


def min_future(robot, px, py, vx, vy, horizon):
    """지금처럼 움직일 때 앞으로 horizon초 동안 (가장 좁은 간격, 그 시각)."""
    best, when = clearance(robot, px, py), 0.0
    if robot is None:
        return best, when
    x, y, yaw, v, w = robot
    dt = 0.2
    for i in range(1, int(horizon / dt) + 1):
        yaw += w * dt
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        c = clearance((x, y, yaw, v, w), px + vx * i * dt, py + vy * i * dt)
        if c < best:
            best, when = c, i * dt
    return best, when


def push_out(x, y, margin=0.3):
    """벽·구조물 안으로 들어간 위치를 가장 가까운 바깥으로 밀어냄."""
    x = min(max(x, ROOM[0] + margin), ROOM[1] - margin)
    y = min(max(y, ROOM[2] + margin), ROOM[3] - margin)
    for x0, x1, y0, y1 in BLOCKS:
        x0, x1, y0, y1 = x0 - margin, x1 + margin, y0 - margin, y1 + margin
        if x0 < x < x1 and y0 < y < y1:
            d = {(x0, y): x - x0, (x1, y): x1 - x, (x, y0): y - y0, (x, y1): y1 - y}
            x, y = min(d, key=d.get)
    return x, y


def line_free(x0, y0, x1, y1):
    n = max(2, int(math.hypot(x1 - x0, y1 - y0) / 0.2))
    return all(push_out(*p, 0.2) == p for p in ((x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n) for i in range(n + 1)))


class Person:
    def __init__(self, name, node, speed, careless, rng):
        self.name, self.rng, self.base, self.careless = name, rng, speed, careless
        self.label = name.replace('worker_', '작업자 ')      # 화면에 보일 이름
        self.x, self.y = NODES[node]
        self.node, self.yaw, self.v = node, rng.uniform(-3, 3), 0.0
        self.state, self.until = 'PAUSE', rng.uniform(0, 3)
        self.path, self.blind, self.danger_since, self.safe_since, self.go_until = [], False, None, None, 0.0
        self.react, self.patience, self.blocked, self.phase = 0.5, 2.0, 0.0, rng.uniform(0, 6)
        self.robot_moved = -99.0                           # 지게차가 마지막으로 움직인 때
        self.alert_until = -1.0                            # 경적을 듣고 지게차를 의식하는 동안
        self.in_lane = 0.0                                 # 서 있는 지게차 앞길에 머문 시간 [s]
        self.hurry_until, self.hold, self.hold_free = -1.0, 0.0, 0.0      # 서둘러 걷는 동안, 지게차를 먼저 보내느라 선 시간 [s], 다시 양보할 수 있는 때
        self.fall_t, self.rising = None, False              # 쓰러짐 동작의 시각 [s] (None = 안 쓰러짐), 일어나는 중
        self.clear, self.back = 99.0, False                # back: 지게차를 본 채 뒷걸음질

    # ---- 길 고르기
    def plan(self, avoid=None, robot=None):
        rng = self.rng
        here = min(NODES, key=lambda k: math.hypot(NODES[k][0] - self.x, NODES[k][1] - self.y)
                   + (0 if line_free(self.x, self.y, *NODES[k]) else 50))
        goal = rng.choice([k for k, p in NODES.items() if math.hypot(p[0] - self.x, p[1] - self.y) > 3.5])
        cost = {}
        for e in EDGES:                      # 길이에 매번 다른 배율 → 같은 목적지도 다른 길
            a, b = e.split('-')
            w = math.dist(NODES[a], NODES[b]) * rng.uniform(0.6, 1.7)
            if avoid and min(math.dist(NODES[a], avoid), math.dist(NODES[b], avoid)) < 2.0:
                w += 20
            if robot and any(self.lane(robot, *NODES[k])[2] or clearance(robot, *NODES[k]) < 1.2 for k in (a, b)):      # 기다리는 지게차 앞길은 돌아감
                w += 20
            cost.setdefault(a, []).append((b, w))
            cost.setdefault(b, []).append((a, w))
        q, seen = [(0.0, here, [here])], set()
        while q:
            d, k, p = heapq.heappop(q)
            if k == goal:
                break
            if k in seen:
                continue
            seen.add(k)
            for b, w in cost[k]:
                heapq.heappush(q, (d + w, b, p + [b]))
        if len(p) > 1 and line_free(self.x, self.y, *NODES[p[1]]):
            p = p[1:]
        self.path = [push_out(NODES[k][0] + rng.uniform(-0.45, 0.45), NODES[k][1] + rng.uniform(-0.45, 0.45), 0.45)
                     for k in p]
        self.node = goal
        self.blind = rng.random() < self.careless
        self.cruise = self.base * rng.uniform(0.85, 1.15)

    def route(self, spot, robot):
        """정해진 자리까지 지점들을 이어 가는 길. 지게차 옆 지점은 피함."""
        def near(q):
            return min(NODES, key=lambda k: math.dist(NODES[k], q) + (0 if line_free(*q, *NODES[k]) else 50))
        a, b = near((self.x, self.y)), near(spot)
        q, seen = [(0.0, a, [a])], set()
        while q:
            d, k, p = heapq.heappop(q)
            if k == b:
                self.path = [NODES[n] for n in p] + [spot]
                return
            if k in seen:
                continue
            seen.add(k)
            for e in EDGES:
                m, n = e.split('-')
                if k in (m, n):
                    o = n if k == m else m
                    heapq.heappush(q, (d + math.dist(NODES[k], NODES[o]) + (20 if clearance(robot, *NODES[o]) < 0.8 else 0), o, p + [o]))

    def set(self, state, until=0.0):
        self.state, self.until, self.danger_since, self.safe_since = state, until, None, None
        self.shock = until - 1.2 if state == 'STARTLED' else 0.0

    def aware(self, t, robot):
        """지금 지게차를 알아챌 수 있나: 앞쪽에 보이거나, 아주 가깝거나, 방금 경적을 들었거나."""
        if robot is None or t < self.alert_until or self.clear < SENSE:
            return True
        return abs(wrap(math.atan2(robot[1] - self.y, robot[0] - self.x) - self.yaw)) < SIGHT

    def steer(self, want, speed, others):
        """보이는 사람과 부딪히지 않을 (방향, 속도). 원래 가려던 쪽에서 가장 덜 벗어나는 것을 고름."""
        near = []
        for o in others:
            dx, dy = o.x - self.x, o.y - self.y
            d = math.hypot(dx, dy)
            if d < 4.5 and (d < 1.0 or abs(wrap(math.atan2(dy, dx) - self.yaw)) < SIGHT):
                go = o.yaw + (math.pi if o.back else 0.0)
                near.append((dx, dy, o.v * math.cos(go), o.v * math.sin(go), min(d, PASS)))
        if not near:
            return want, speed
        best = None
        for off in (0.0, -0.3, 0.3, -0.6, 0.6, -0.9, 0.9, -1.3, 1.3, -1.8, 1.8):
            a = want + off
            ahead = (self.x + 0.6 * math.cos(a), self.y + 0.6 * math.sin(a))
            wall = 2.0 if push_out(*ahead) != ahead else 0.0
            for k in (1.0, 0.6, 0.25, 0.0):
                if k == 0.0 and off:
                    continue
                vx, vy = k * speed * math.cos(a), k * speed * math.sin(a)
                cost = abs(off) * 0.6 + (0.1 if off > 0 else 0.0) + (1 - k) * 1.1 + wall * (k > 0)      # 같은 값이면 오른쪽
                for dx, dy, ox, oy, room in near:
                    ux, uy = ox - vx, oy - vy
                    uu = ux * ux + uy * uy
                    tc = max(0.0, min(2.5, -(dx * ux + dy * uy) / uu)) if uu > 1e-6 else 0.0
                    gap = math.hypot(dx + ux * tc, dy + uy * tc)
                    if gap < PASS:
                        cost += 6.0 * (PASS - gap) * (1 - 0.25 * tc)
                        if tc > 0 and gap < room - 0.02 and gap < TOUCH:      # 몸이 닿을 길은 피함
                            cost += 2.0 * (1 - 0.3 * tc)
                if best is None or cost < best[0]:
                    best = (cost, a, k * speed)
        return best[1], best[2]

    def bodies(self):
        """남이 피해 갈 자리. 누워 있으면 머리·다리 쪽에도 사람이 있는 것으로 침."""
        if self.fall_t is None:
            return [self]
        return [SimpleNamespace(x=self.x + d * math.cos(self.yaw), y=self.y + d * math.sin(self.yaw), v=0.0, yaw=self.yaw, back=False)
                for d in (-0.7, 0.0, 0.6)]

    def step_fall(self, t, dt):
        """쓰러져 있는 동안: 동작 시각만 흐르고 자리는 그대로."""
        self.v, self.back = 0.0, False
        if not self.rising:
            self.fall_t = min(self.fall_t + dt, FALL_DOWN)
            self.rising = t > self.until
            return f'{self.label}: 일어나는 중' if self.rising else None
        self.fall_t += 1.4 * dt
        if self.fall_t < FALL_END:
            return None
        self.fall_t, self.rising, self.blind, self.path = None, False, False, []
        self.patience = 0.3
        self.set('WAIT', t)                                # 일어나 지게차를 본 뒤 다시 걸음
        return f'{self.label}: 일어나서 다시 움직임'

    def lane(self, robot, x, y):
        """지게차 기준 (앞으로, 왼쪽으로) 거리와, 지게차 앞길 안인지."""
        dx, dy = x - robot[0], y - robot[1]
        c, s = math.cos(robot[2]), math.sin(robot[2])
        u, v = dx * c + dy * s, -dx * s + dy * c
        return u, v, 0.0 < u < LANE_AHEAD and abs(v) < LANE

    def step_aside(self, t, robot):
        """기다려 주는 지게차 앞길에 서 있으면, 가려던 길보다 먼저 가까운 옆으로 빠짐."""
        self.hurry_until = t + 5.0
        u, v, inside = self.lane(robot, self.x, self.y)
        if not inside:
            return
        c, s = math.cos(robot[2]), math.sin(robot[2])
        near = 1 if v >= 0 else -1
        for side in (near, -near):
            for out in (LANE + 0.6, LANE + 0.2):
                q = (robot[0] + (u + 0.3) * c - side * out * s, robot[1] + (u + 0.3) * s + side * out * c)
                if push_out(*q, 0.3) == q and line_free(self.x, self.y, *q):
                    self.path = [q]                        # 빠진 자리에서 잠깐 섰다가 새 길을 고름
                    return

    def let_go(self, t, dt, robot):
        """막 달리던 지게차가 서 있을 때, 그 앞길로 곧 들어서게 되면 최대 8초 서서 먼저 보냄."""
        if robot is None or t < self.hold_free or self.lane(robot, self.x, self.y)[2]:
            self.hold = 0.0
            return False
        far = 5.0 if CROSS[0] - 0.6 < self.x < CROSS[1] + 0.6 else 2.5                  # 횡단보도 위에서는 더 일찍 섬
        if not any(self.lane(robot, self.x + self.cruise * k * 0.25 * math.cos(self.yaw), self.y + self.cruise * k * 0.25 * math.sin(self.yaw))[2]
                   for k in range(int(far / 0.25) + 1)):
            self.hold = 0.0
            return False
        self.hold += dt
        if self.hold > 8.0:
            self.hold, self.hold_free = 0.0, t + 15.0
            return False
        return True

    # ---- 한 번 판단 (dt초). 이벤트 글이 있으면 돌려줌
    def step(self, t, dt, robot, others):
        ev = None
        self.clear = c = clearance(robot, self.x, self.y)
        if self.fall_t is not None:
            return self.step_fall(t, dt)
        moving = robot is not None and abs(robot[3]) > 0.08
        turning = robot is not None and abs(robot[4]) > 0.1
        moving = moving or turning
        if moving:
            self.robot_moved = t
        aware = self.aware(t, robot)
        target, speed, face, self.back = None, 0.0, None, False
        if self.state == 'PAUSE':
            if moving and aware and min_future(robot, self.x, self.y, 0, 0, 2.0)[0] < 0.7:     # 서서 일하다가도 지게차가 오면 비킴
                self.set('WAIT', t)
                self.patience = self.rng.uniform(0.4, 1.0)
            elif t >= self.until:
                self.plan(robot=robot if robot is not None and t - self.robot_moved < 20 else None)
                self.set('WALK')
        if self.state == 'GOFALL':                         # 쓰러질 자리로 걸어감 (자리는 Crowd가 계속 고쳐 줌)
            if self.path:
                target, speed = self.path[0], 1.45
                if math.hypot(target[0] - self.x, target[1] - self.y) < (0.45 if len(self.path) > 1 else 0.25):
                    self.path.pop(0)
            else:
                face = robot
        if self.state == 'DASH':
            target, speed = self.dash_point(robot), 1.9
            near = math.hypot(target[0] - self.x, target[1] - self.y) < 0.3
            if near or c < 1.0 or t > self.until:
                ev = f'{self.label}: 지게차 앞에서 놀라 멈춤 (간격 {c:.1f} m)'
                self.set('STARTLED', t + 2.5)
        if self.state == 'STARTLED':
            target, speed = None, 0.0
            face = robot
            if t >= self.until or (moving and c < 0.6 and t > self.shock):     # 굳어 있다가도 계속 다가오면 물러남
                self.blind = False
                self.patience = self.rng.uniform(0.4, 1.0)
                self.set('WAIT', t)                        # 정신 차리고 비켜선 뒤 다시 걸음
        if self.state == 'WALK' and robot is not None and not moving:
            while self.path and clearance(robot, *self.path[0]) < 1.2:      # 멈춘 지게차 코앞 지점은 못 다가가 맴돌게 되므로 건너뜀
                self.path.pop(0)
            self.in_lane = self.in_lane + dt if self.lane(robot, self.x, self.y)[2] else 0.0
            if self.in_lane > 2.5 and t - self.robot_moved < 60:
                self.in_lane = 0.0
                self.step_aside(t, robot)
        if self.state == 'WALK':
            if not self.path:
                on_way = CROSS[0] - 0.4 < self.x < CROSS[1] + 0.4 or (robot is not None and t - self.robot_moved < 20 and self.lane(robot, self.x, self.y)[2])
                self.set('PAUSE', t + (0.0 if on_way else self.rng.uniform(2, 8)))       # 길 위에서는 쉬지 않음
            else:
                target, speed = self.path[0], self.cruise * (1 + 0.08 * math.sin(0.7 * t + self.phase))
                if t < self.hurry_until:
                    speed = max(speed, HURRY)
                elif not moving and t - self.robot_moved < 20 and aware and not self.blind and self.let_go(t, dt, robot):
                    speed = 0.0
                left = math.hypot(target[0] - self.x, target[1] - self.y)
                taken = any(o.v < 0.1 and math.hypot(target[0] - o.x, target[1] - o.y) < PASS for o in others)
                if left < (1.6 if taken else 0.45 if len(self.path) > 1 else 0.2):      # 누가 서 있는 지점은 지나침
                    self.path.pop(0)
                vx, vy = speed * math.cos(self.yaw), speed * math.sin(self.yaw)
                fut, when = min_future(robot, self.x, self.y, vx, vy, 2.6)
                if moving and (self.blind or not aware) and (c < 0.8 or (fut < 0.1 and when < 0.9)):
                    ev = f'{self.label}: 한눈팔다 지게차를 보고 놀라 멈춤 (간격 {c:.1f} m)'
                    self.set('STARTLED', t + self.rng.uniform(1.2, 2.2))
                    speed = 0.0
                elif moving and aware and not self.blind and t > self.go_until and fut < 0.8 and c < 4.5:
                    if self.danger_since is None:
                        self.danger_since, self.react = t, self.rng.uniform(0.3, 0.7)
                    elif t - self.danger_since > self.react:
                        ev = f'{self.label}: 지게차를 보고 멈춤 (간격 {c:.1f} m)'
                        self.set('WAIT', t)
                        self.patience, speed = self.rng.uniform(0.4, 1.0), 0.0
                else:
                    self.danger_since = None
        if self.state == 'WAIT':
            target, speed, face = None, 0.0, robot
            stand, _ = min_future(robot, self.x, self.y, 0, 0, 2.5)
            if robot is not None and (c < 0.8 or turning and c < 1.3):     # 너무 가까움(돌 때는 포크가 휘두름) → 물러남
                away = self.away(robot)
                target, speed, self.back = (self.x + math.cos(away), self.y + math.sin(away)), 0.9, True
            elif moving and stand < 0.6:                          # 서 있으면 치일 자리 → 지게차 길에서 옆으로 비켜섬
                side = math.copysign(1, -math.sin(robot[2]) * (self.x - robot[0]) + math.cos(robot[2]) * (self.y - robot[1]))
                target = (self.x - side * math.sin(robot[2]), self.y + side * math.cos(robot[2]))
                speed, self.back = 0.9, True
            th = math.atan2(self.path[0][1] - self.y, self.path[0][0] - self.x) if self.path else self.yaw
            walk, _ = min_future(robot, self.x, self.y, self.base * math.cos(th), self.base * math.sin(th), 2.6)
            if (moving and walk > 1.0) or not moving:
                self.safe_since = self.safe_since or t
                if t - self.safe_since > (0.6 if moving else self.patience):
                    self.go_until = t + (0.0 if moving else 4.0)
                    ev = f'{self.label}: {"지게차가 지나가서" if moving else "지게차가 기다려 줘서"} 다시 걸음'
                    self.set('WALK')
                    if not moving and robot is not None:
                        self.step_aside(t, robot)
            else:
                self.safe_since = None
        self.move(dt, target, speed, face, robot, others, t)
        return ev

    def away(self, robot):
        """0.5 m 움직였을 때 (지금 + 1초 뒤) 지게차와 가장 멀어지는 방향. 벽·구조물 쪽은 뺌."""
        def gain(a):
            q = (self.x + 0.5 * math.cos(a), self.y + 0.5 * math.sin(a))
            return min_future(robot, *q, 0, 0, 1.0)[0] + 0.3 * clearance(robot, *q) if push_out(*q) == q else -9.0
        return max((i * math.pi / 8 for i in range(16)), key=gain)

    def dash_point(self, robot):
        """지게차 진행 방향으로 포크 끝 앞 1.3 m."""
        d = FRONT + 1.3
        return push_out(robot[0] + d * math.cos(robot[2]), robot[1] + d * math.sin(robot[2]))

    def move(self, dt, target, speed, face, robot, others, t):
        acc = 1.6 if speed > self.v else 3.5
        self.v += max(-acc * dt, min(acc * dt, speed - self.v))
        if target is None or self.back:
            want = math.atan2(face[1] - self.y, face[0] - self.x) if face is not None else self.yaw
            if self.v < 0.15 or self.back:
                self.yaw = wrap(self.yaw + max(-2.5 * dt, min(2.5 * dt, wrap(want - self.yaw))))
        else:
            want = math.atan2(target[1] - self.y, target[0] - self.x)
            if self.state in ('WALK', 'GOFALL'):
                far = math.hypot(target[0] - self.x, target[1] - self.y) > 1.0
                want += 0.14 * math.sin(0.5 * t + 2 * self.phase) if far else 0.0     # 살짝 휘며 걸음
                want, limit = self.steer(want, speed, others)
                self.v = max(min(self.v, limit), self.v - 3.5 * dt)
                if self.clear < 1.0 and robot is not None:                            # 서 있는 지게차는 돌아감
                    away = math.atan2(self.y - robot[1], self.x - robot[0])
                    if abs(wrap(want - away)) > math.pi / 2:
                        want = away + math.copysign(math.pi / 2, wrap(want - away))
            turn = 5.0 if self.state in ('DASH', 'WAIT') else 2.4
            err = wrap(want - self.yaw)
            self.yaw = wrap(self.yaw + max(-turn * dt, min(turn * dt, err)))
            if abs(err) > 1.0:
                self.v = min(self.v, 0.35)                 # 크게 돌 때는 거의 제자리에서
        go = math.atan2(target[1] - self.y, target[0] - self.x) if self.back else self.yaw
        nx, ny = push_out(self.x + self.v * math.cos(go) * dt, self.y + self.v * math.sin(go) * dt)
        nc = clearance(robot, nx, ny)
        if nc < 0.5 and nc < self.clear:                   # 지게차로 걸어 들어가지 않음
            nx, ny, self.v = self.x, self.y, 0.0
        d = math.hypot(nx - self.x, ny - self.y)
        if d > 2.0 * dt:                                   # 구조물 밖으로 밀려날 때도 순간 이동하지 않음
            nx, ny = self.x + (nx - self.x) * 2.0 * dt / d, self.y + (ny - self.y) * 2.0 * dt / d
        for o in others:
            if math.hypot(nx - o.x, ny - o.y) < (0.5 if self.state == 'DASH' or self.back else TOUCH) and math.hypot(nx - o.x, ny - o.y) < math.hypot(self.x - o.x, self.y - o.y):
                nx, ny, self.v = self.x, self.y, 0.0
        moved = math.hypot(nx - self.x, ny - self.y)
        self.blocked = self.blocked + dt if self.state in ('WALK', 'GOFALL') and self.path and moved < 0.15 * dt else 0.0
        if self.blocked > 3.0:                             # 막혔으면 다른 길로
            self.blocked = 0.0
            if self.state == 'GOFALL':
                self.set('WALK')                           # 못 가는 자리 → Crowd가 다른 사람을 고름
            self.plan(avoid=robot[:2] if robot else None)
            o = min(others, key=lambda o: math.hypot(o.x - self.x, o.y - self.y), default=None)
            if o is not None and math.hypot(o.x - self.x, o.y - self.y) < 0.8:      # 사람끼리 막힘 → 서로 물러남
                a = math.atan2(self.y - o.y, self.x - o.x) + self.rng.uniform(-0.6, 0.6)
                self.path.insert(0, push_out(self.x + 1.2 * math.cos(a), self.y + 1.2 * math.sin(a), 0.45))
        self.x, self.y, self.v = nx, ny, (moved / dt if moved < self.v * dt * 0.5 else self.v)


class Crowd:
    def __init__(self, names, seed=None):
        self.seed = seed if seed is not None else random.randrange(10 ** 6)
        rng = random.Random(self.seed)
        # (출발 지점, 걷는 속도, 한눈팔 확률)
        setup = [('c1', 1.1, 0.15), ('n5', 1.25, 0.3), ('s4', 0.95, 0.45)]
        self.people = [Person(n, *setup[i % 3], random.Random(rng.random())) for i, n in enumerate(names)]
        self.want_surprise = None
        self.fall_stuck = 0.0
        self.want_fall, self.fall_drive, self.faller, self.drove = None, False, None, None

    def surprise(self, t):
        """돌발 요청: 60초 안에 지게차가 달리고 닿을 수 있는 사람이 있으면 뛰어듦."""
        self.want_surprise = t + 60.0

    def fall(self, t, drive=False):
        """쓰러짐 요청. drive=True면 지게차가 앞으로 달릴 때까지 길목에서 기다렸다가 그 앞에서 쓰러짐."""
        if any(p.fall_t is not None for p in self.people):
            return '이미 쓰러진 사람이 있음'
        self.want_fall, self.fall_drive, self.drove = t + 120.0, drive, None      # drove: 요청 뒤 지게차가 처음 달린 때
        return None

    def rise(self, t):
        """쓰러진 사람은 일어나고, 아직이면 요청을 취소."""
        if self.faller is not None and self.faller.state == 'GOFALL':
            self.faller.set('PAUSE', t)
        self.want_fall = self.faller = None
        for p in self.people:
            if p.fall_t is not None:
                p.until = t

    def step_want_fall(self, t, dt, robot):
        if robot is None:
            return None
        if self.drove is None and (not self.fall_drive or robot[3] > 0.25 and abs(robot[4]) < 0.3):
            self.drove = t
            self.want_fall = t + 30.0                      # 달리기 시작했는데 30초 안에 자리가 안 나면 그만둠 (길목을 막고 서 있지 않게)
        if t > self.want_fall:
            self.rise(t)
            return '쓰러짐 취소: 지게차 앞으로 갈 수 있는 사람이 없었음'
        p = self.faller                                    # 서로 기다리며 막히면 포기하고 비킴
        stuck = p is not None and abs(robot[3]) < 0.05 and p.v < 0.1 and math.dist((p.x, p.y), robot[:2]) < 5.0 \
            and abs(wrap(math.atan2(p.y - robot[1], p.x - robot[0]) - robot[2])) < 0.7
        self.fall_stuck = self.fall_stuck + dt if stuck else 0.0
        if self.fall_stuck > 8.0:
            self.rise(t)
            return '쓰러짐 취소: 지게차 길을 막고 있어 비킴'
        h = (math.cos(robot[2]), math.sin(robot[2]))
        ready = self.drove is not None
        # 이미 알맞은 자리에 있는 사람이 있으면 그 사람이 쓰러짐 (걸어가던 사람 먼저)
        for p in sorted(self.people, key=lambda p: p is not self.faller):
            d = math.hypot(p.x - robot[0], p.y - robot[1])
            off = abs(wrap(math.atan2(p.y - robot[1], p.x - robot[0]) - robot[2]))
            if ready and p.state != 'DASH' and FALL_NEAR < d < FALL_FAR and off < FALL_VIEW and line_free(robot[0], robot[1], p.x, p.y) \
                    and all(math.hypot(o.x - p.x, o.y - p.y) > 1.2 for o in self.people if o is not p) \
                    and all(push_out(p.x + k * math.cos(p.yaw), p.y + k * math.sin(p.yaw), 0.1)
                            == (p.x + k * math.cos(p.yaw), p.y + k * math.sin(p.yaw)) for k in (-1.0, 0.8)):
                if self.faller not in (None, p) and self.faller.state == 'GOFALL':
                    self.faller.set('PAUSE', t)
                p.set('FALL', t + FALL_MAX)
                p.fall_t, p.rising, p.v, p.path = 0.0, False, 0.0, []
                self.want_fall, self.faller = None, None
                return f'쓰러짐: {p.label}, 지게차 앞 {d:.1f} m'
        # 갈 자리: 달리는 중이거나 바로 쓰러질 때는 지게차 앞 3.6 m, 기다릴 때는 횡단보도 건너 지게차 길 옆
        spot = push_out(robot[0] + 3.6 * h[0], robot[1] + 3.6 * h[1], 0.45) if ready else (-6.7, math.copysign(6.2, robot[1]))
        if self.faller is None or self.faller.state != 'GOFALL':
            free = [p for p in self.people if p.state in ('WALK', 'PAUSE', 'WAIT')]
            if not free:
                return None
            self.faller = min(free, key=lambda p: math.dist((p.x, p.y), spot) + (0 if line_free(p.x, p.y, *spot) else 4))
            self.faller.set('GOFALL')
            self.faller.path = []
        p = self.faller
        if line_free(p.x, p.y, *spot) and not self.near_path(robot, p, spot):
            p.path = [spot] if math.dist((p.x, p.y), spot) > 0.25 else []
        elif not p.path or math.dist(p.path[-1], spot) > 1.5:
            p.route(spot, robot)
        return None

    @staticmethod
    def near_path(robot, p, spot):
        """곧장 가면 지게차에 너무 붙어 지나가나."""
        return any(clearance(robot, p.x + (spot[0] - p.x) * i / 10, p.y + (spot[1] - p.y) * i / 10) < 0.8 for i in range(1, 11))

    def horn(self, t, robot):
        """지게차 경적: 들은 사람은 잠깐 지게차를 의식함."""
        heard = []
        for p in self.people:
            if robot is not None and t > p.alert_until and math.hypot(p.x - robot[0], p.y - robot[1]) < HORN_RANGE \
                    and p.rng.random() < HORN_HEAR:
                p.alert_until, p.blind = t + HORN_TIME, False
                heard.append(p.label)
        return f'경적을 듣고 지게차를 의식함: {", ".join(heard)}' if heard else None

    def step(self, t, dt, robot):
        events = []
        if self.want_surprise is not None:
            if t > self.want_surprise:
                self.want_surprise = None
                events.append('돌발 취소: 60초 동안 달리는 지게차 근처에 사람이 없었음')
            elif robot is not None and robot[3] > 0.4 and abs(robot[4]) < 0.3:
                best = None
                for p in self.people:
                    if p.fall_t is not None or p.state == 'GOFALL':
                        continue
                    for i in range(2, 21):                 # 지게차가 i*0.2초 뒤 있을 곳 앞까지 1.9 m/s로 갈 수 있나
                        d = robot[3] * i * 0.2 + FRONT + 1.3
                        q = (robot[0] + d * math.cos(robot[2]), robot[1] + d * math.sin(robot[2]))
                        if math.dist(q, (p.x, p.y)) <= 1.9 * i * 0.2 - 0.3 and push_out(*q) == q \
                                and line_free(p.x, p.y, *q):
                            if best is None or i < best[0]:
                                best = (i, p)
                            break
                if best:
                    best[1].set('DASH', t + best[0] * 0.2 + 1.0)
                    self.want_surprise = None
                    events.append(f'돌발: {best[1].label}, 지게차 앞으로 뛰어듦')
        if self.want_fall is not None:
            e = self.step_want_fall(t, dt, robot)
            if e:
                events.append(e)
        for p in self.people:
            e = p.step(t, dt, robot, [b for o in self.people if o is not p for b in o.bodies()])
            if e:
                events.append(e)
        return events
