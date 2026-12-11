"""사람 판단(people_brain) 시험: Gazebo 없이 가짜 지게차(사람이 앞 2 m 안이면 멈춤)를 돌려 빠르게 확인.

  python3 src/factory_gazebo/scripts/people_test.py [시뮬레이션 분=20]
"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'plugins'))
import people_brain as pb  # noqa: E402

ROUTE = [(-8, -4), (-2.6, -0.2), (-6.6, 1.5), (0, 4.3), (-6.6, 0.5), (0, -4.3), (-6.6, -1.5), (-8, -4)]


def run(seed, minutes, surprise):
    crowd = pb.Crowd(['worker_1', 'worker_2', 'worker_3'], seed)
    x, y, yaw, v, k, dt = -8.0, -4.0, 0.0, 0.0, 1, 1 / 30
    n = {'보고 멈춤': 0, '놀라 멈춤': 0, '뛰어듦': 0, '지나가서': 0, '기다려 줘서': 0, '취소': 0}
    low, inside, stuck, cells, travel, jump = 9.0, 0, 0, [set() for _ in range(3)], 0.0, 0.0
    laps, still = 0, [0.0] * 3
    for i in range(int(minutes * 60 / dt)):
        t = i * dt
        tx, ty = ROUTE[k]
        err = pb.wrap(math.atan2(ty - y, tx - x) - yaw)
        near = any(0 < (u := (p.x - x) * math.cos(yaw) + (p.y - y) * math.sin(yaw)) < 3.3
                   and abs(-(p.x - x) * math.sin(yaw) + (p.y - y) * math.cos(yaw)) < 0.6 for p in crowd.people)
        goal = 0.0 if near or abs(err) > 0.2 else 1.0
        v += max(-1.2 * dt, min(0.8 * dt, goal - v))
        w = 0.0 if near else max(-0.8, min(0.8, 2 * err))
        x, y, yaw = x + v * math.cos(yaw) * dt, y + v * math.sin(yaw) * dt, pb.wrap(yaw + w * dt)
        if math.hypot(tx - x, ty - y) < 0.4:
            k = (k + 1) % len(ROUTE)
            laps += k == 0
        if surprise and i % int(60 / dt) == 0 and i:
            crowd.surprise(t)
        before = [(p.x, p.y) for p in crowd.people]
        for e in crowd.step(t, dt, (x, y, yaw, v, w)):
            for key in n:
                n[key] += key in e
        for j, p in enumerate(crowd.people):
            d = math.dist(before[j], (p.x, p.y))
            travel, jump = travel + d, max(jump, d / dt)
            c = pb.clearance((x, y, yaw, v, w), p.x, p.y)
            low = min(low, c)
            inside += pb.push_out(p.x, p.y, 0.25) != (p.x, p.y)
            cells[j].add((round(p.x), round(p.y)))
            still[j] = 0.0 if d > 1e-4 else still[j] + dt
            stuck = max(stuck, still[j])
    return n, low, inside, stuck, [len(c) for c in cells], travel, jump, laps


if __name__ == '__main__':
    mins = float(sys.argv[1]) if len(sys.argv) > 1 else 20
    for sup in (False, True):
        print('돌발 매분' if sup else '돌발 없음')
        for seed in range(5):
            n, low, inside, stuck, cells, travel, jump, laps = run(seed, mins, sup)
            print(f'  씨앗 {seed}: {n} | 최소 간격 {low:.2f} m, 구조물 안 {inside}, 가장 오래 서 있음 {stuck:.0f}초, '
                  f'지나간 1 m 칸 {cells}, 걸은 거리 {travel:.0f} m, 최고 속도 {jump:.1f} m/s, 지게차 {laps}바퀴')
