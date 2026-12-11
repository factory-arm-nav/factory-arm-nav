"""전체 공장 점검: 분류 N개 → 4색을 차례로 반출. 걸린 시간과 사람 경보를 기록한다.

사람 없이 켠 시뮬레이션에서 돌리면 사람 경보는 모두 오탐이다 (로봇팔·상자를 사람으로 보는지 확인, D-126).
  ./factory.sh start --no-gui
  python3 src/forklift_mission/scripts/factory_check.py --sort 4 -o experiments/forklift/factory_check.json
"""
import argparse
import json
import threading
import time

import rclpy
from factory_interfaces.msg import Inventory, SafetyAlert
from factory_interfaces.srv import StartSorting
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--sort', type=int, default=4)
    ap.add_argument('--colors', default='RED,BLUE,GREEN,YELLOW')
    ap.add_argument('-o', default='experiments/forklift/factory_check.json')
    a = ap.parse_args()
    rclpy.init()
    n, st = Node('factory_check'), dict(inv=None, fetch={}, stops=0, stop=False)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    alerts = []

    def on_alert(m):
        if m.level > SafetyAlert.LEVEL_INFO:
            alerts.append((round(time.time() - t0, 1), m.type, m.message))

    def on_stop(m):
        st['stops'] += m.data and not st['stop']
        st['stop'] = m.data
    n.create_subscription(Inventory, '/inventory', lambda m: st.__setitem__('inv', m), 10)
    n.create_subscription(String, '/sort_manager/fetch_status', lambda m: st.__setitem__('fetch', json.loads(m.data)), latched)
    n.create_subscription(SafetyAlert, '/safety/alert', on_alert, 10)
    n.create_subscription(Bool, '/safety/stop', on_stop, latched)
    t0 = time.time()
    threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()

    def call(typ, srv, req):
        c = n.create_client(typ, srv)
        if not c.wait_for_service(timeout_sec=30):
            raise SystemExit(f'{srv} 서비스가 없음')
        f = c.call_async(req)
        while not f.done():
            time.sleep(0.05)
        return f.result()

    def wait(cond, limit):
        t = time.time()
        while not cond():
            if time.time() - t > limit:
                return None
            time.sleep(0.2)
        return round(time.time() - t, 1)
    res = []
    if a.sort:
        print(call(StartSorting, '/sort_manager/start', StartSorting.Request(target_count=a.sort)).message, flush=True)
        t = wait(lambda: st['inv'] and st['inv'].sort_state == 'DONE' and st['inv'].processed >= a.sort, 900)
        res.append(dict(step=f'분류 {a.sort}개', seconds=t, ok=t is not None))
        print(res[-1], flush=True)
    for c in a.colors.split(','):
        k, s0 = len(alerts), st['stops']
        st['fetch'] = {}
        r = call(Trigger, f'/sort_manager/fetch_{c.lower()}', Trigger.Request())
        t = wait(lambda: st['fetch'].get('stage') in ('DONE', 'FAILED', 'CANCELED'), 600) if r.success else None
        res.append(dict(step=f'{c} 반출', seconds=t, ok=st['fetch'].get('stage') == 'DONE', stops=st['stops'] - s0,
                        alerts=alerts[k:], note=r.message if not r.success else st['fetch'].get('error', '')))
        print({**res[-1], 'alerts': [x[2] for x in alerts[k:]][:6]}, flush=True)
    print(f"== 성공 {sum(x['ok'] for x in res)}/{len(res)}, 안전 정지 {st['stops']}번, 경보 {len(alerts)}번")
    with open(a.o, 'w') as f:
        json.dump(dict(steps=res, alerts=alerts, stops=st['stops']), f, ensure_ascii=False, indent=1)


if __name__ == '__main__':
    main()
