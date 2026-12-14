#!/usr/bin/env python3
"""분류 KPI 측정: 켜진 전체 공장(moving 모드)에서 상자 N개를 분류하고 README 7절의 분류 지표를 잰다.

  ./factory.sh start --no-gui
  python3 src/sorting_vision/scripts/sort_kpi.py --count 20 -o experiments/sorting/sort_kpi_n20.json

재는 것
- 상자당 분류 성공률: 팔레트에 놓인 상자 수 / N  (분류 관리자 /inventory 기준)
- 추적 픽 성공률: 컨베이어를 멈추지 않고 첫 시도에 집은 비율 (팔 결과 기록 jsonl 기준)
- 컨베이어 정지 폴백 비율: 추적을 놓쳐 벨트를 세우고 정지 픽으로 넘어간 비율
- 낙하·미끄러짐: 놓은 위치가 정해진 칸에서 벗어난 상자 (팔 결과의 placed, 허용 40 mm)
- 사이클 타임: 상자가 하나 더 처리될 때까지 걸린 시간 (벽시계 기준, CPU 렌더링 PC)
"""
import argparse
import json
import math
import os
import statistics
import time

import rclpy
from factory_interfaces.msg import Inventory
from factory_interfaces.srv import StartSorting
from rclpy.node import Node

COLORS = ['BLUE', 'RED', 'GREEN', 'YELLOW']


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--count', type=int, default=20)
    ap.add_argument('--report', default='/tmp/factory_moving_pick.jsonl', help='팔 결과 기록 (launch moving_report)')
    ap.add_argument('--timeout', type=float, default=3600.0)
    ap.add_argument('--stall', type=float, default=480.0, help='이 시간 동안 한 개도 안 늘면 멈춘 것으로 보고 끝냄 [s]')
    ap.add_argument('-o', '--out', default='experiments/sorting/sort_kpi.json')
    a = ap.parse_args()

    rclpy.init()
    n = Node('sort_kpi')
    st = dict(inv=None)
    n.create_subscription(Inventory, '/inventory', lambda m: st.__setitem__('inv', m), 10)
    cli = n.create_client(StartSorting, '/sort_manager/start')

    def spin_until(cond, timeout):
        t0 = time.time()
        while time.time() - t0 < timeout:
            rclpy.spin_once(n, timeout_sec=0.1)
            if cond():
                return True
        return False

    if not spin_until(lambda: st['inv'] is not None and cli.service_is_ready(), 120):
        raise SystemExit('분류 관리자가 없음 (./factory.sh start 먼저)')
    report_lines0 = sum(1 for _ in open(a.report)) if os.path.exists(a.report) else 0
    inv0 = st['inv']
    p0, stops0 = inv0.processed, inv0.conveyor_stops

    # 'Waiting for overhead RGB…'이면 준비될 때까지 다시 요청
    t_req = time.time()
    while True:
        fut = cli.call_async(StartSorting.Request(target_count=a.count))
        rclpy.spin_until_future_complete(n, fut, timeout_sec=20)
        r = fut.result()
        if r and r.accepted:
            break
        if time.time() - t_req > 300:
            raise SystemExit(f'분류 시작 거절: {r.message if r else "응답 없음"}')
        print('시작 대기:', r.message if r else '응답 없음', flush=True)
        spin_until(lambda: False, 5)
    t0 = time.time()
    print(f'분류 {a.count}개 시작', flush=True)

    marks = [(t0, p0)]
    last = p0
    states = []

    def tick():
        nonlocal last
        inv = st['inv']
        if inv.processed != last:
            marks.append((time.time(), inv.processed))
            print(f'  {inv.processed - p0}/{a.count}  {time.time() - t0:6.1f}s  팔레트 {list(inv.counts)}  '
                  f'정지 {inv.conveyor_stops - stops0}  상태 {inv.sort_state}', flush=True)
            last = inv.processed
        if not states or states[-1] != inv.sort_state:
            states.append(inv.sort_state)
        if time.time() - marks[-1][0] > a.stall:
            print(f'  {a.stall:.0f}초 동안 진행 없음 (상태 {inv.sort_state}) → 중단', flush=True)
            return True
        return inv.processed - p0 >= a.count or (inv.sort_state in ('DONE', 'IDLE') and time.time() - t0 > 10)

    spin_until(tick, a.timeout)
    t_end = time.time()
    inv = st['inv']
    finished = inv.processed - p0 >= a.count

    picks = []
    if os.path.exists(a.report):
        with open(a.report) as f:
            for i, line in enumerate(f):
                if i >= report_lines0 and line.strip():
                    try:
                        picks.append(json.loads(line))
                    except ValueError:
                        pass

    processed = inv.processed - p0
    placed_counts = [int(c) - int(c0) for c, c0 in zip(inv.counts, inv0.counts)]
    first_try = [p for p in picks if p.get('success') and not p.get('fallback')]
    fallback = [p for p in picks if p.get('fallback')]
    failed = [p for p in picks if not p.get('success')]
    misplaced = [p for p in picks if p.get('placed_center') is not None and p.get('placed') is False]
    cycles = [b[0] - a_[0] for a_, b in zip(marks, marks[1:])]
    res = dict(
        date=time.strftime('%Y-%m-%d %H:%M'), count=a.count, finished=finished, seconds=round(t_end - t0, 1),
        processed=processed, placed_by_color=dict(zip(COLORS, placed_counts)), placed_total=sum(placed_counts),
        unsorted=int(inv.unsorted), conveyor_stops=int(inv.conveyor_stops - stops0), sort_states=states,
        picks=len(picks), first_try_success=len(first_try), fallback=len(fallback), failed=len(failed),
        misplaced=len(misplaced),
        cycle_s=dict(mean=round(statistics.mean(cycles), 1), median=round(statistics.median(cycles), 1),
                     min=round(min(cycles), 1), max=round(max(cycles), 1)) if cycles else None,
        errors=[p.get('error') for p in failed],
    )
    pct = lambda x, y: f'{x}/{y} = {100 * x / y:.1f} %' if y else '-'  # noqa: E731
    print('\n=== 분류 KPI ===')
    print('상자당 분류 성공률 :', pct(res['placed_total'], a.count))
    print('추적 픽 첫 시도 성공:', pct(len(first_try), len(picks)))
    print('컨베이어 정지 폴백 :', pct(len(fallback), len(picks)), f'(관리자 집계 정지 {res["conveyor_stops"]}회)')
    print('낙하·칸 벗어남     :', len(misplaced), '/', len(picks))
    print('사이클 타임        :', res['cycle_s'])
    print('전체               :', res['seconds'], 's', '완료' if finished else '시간 초과/중단')
    os.makedirs(os.path.dirname(a.out) or '.', exist_ok=True)
    with open(a.out, 'w') as f:
        json.dump(dict(result=res, picks=picks), f, ensure_ascii=False, indent=1, default=str)
    print('저장:', a.out)
    n.destroy_node()
    rclpy.shutdown()
    return 0 if finished and math.isclose(res['placed_total'], a.count) else 1


if __name__ == '__main__':
    raise SystemExit(main())
