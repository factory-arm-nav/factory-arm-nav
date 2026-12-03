"""성능 측정 (환경 검증 ①, DECISION D-101 Go/No-Go): 시뮬레이션이 돌아가는 동안 RTF·센서 주기·CPU·메모리를 잰다.

사용
  # 터미널 1: 측정할 조건으로 시뮬레이션 (예: 사람 3명 포함)
  ros2 launch forklift_navigation sim_nav.launch.py with_person:=true
  # 터미널 2: 60초 측정 (그동안 drive_check.py 등으로 주행시키면 주행 중 부하)
  python3 src/forklift_navigation/scripts/perf_check.py --duration 60

기준 (D-101): RTF ≥ 0.5, 카메라 ≥ 5 Hz
"""
import argparse
import threading
import time

import rclpy
from gz.msgs10.world_stats_pb2 import WorldStatistics
from gz.transport13 import Node as GzNode
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan

TOPICS = {'카메라 /forklift/camera/image_raw': ('/forklift/camera/image_raw', Image),
          '라이다 /scan': ('/scan', LaserScan)}
# 프로세스 이름(명령 줄 일부) → 표에 쓸 이름
PROCS = {'gz sim': 'Gazebo', 'component_container': 'Nav2', 'parameter_bridge': '브리지',
         'pallet_spawner': '팔레트 스포너', 'control_gui': '관제 GUI'}


def cpu_times():
    with open('/proc/stat') as f:
        v = [int(x) for x in f.readline().split()[1:]]
    return sum(v), v[3] + v[4]          # 전체, 쉼(idle + iowait)


def mem_used_mb():
    info = {}
    with open('/proc/meminfo') as f:
        for line in f:
            k, v = line.split(':')
            info[k] = int(v.split()[0])
    return (info['MemTotal'] - info['MemAvailable']) / 1024, info['MemTotal'] / 1024


def proc_usage():
    """이름별 (CPU 누적 틱, 메모리 MB)."""
    import os
    out = {}
    for pid in filter(str.isdigit, os.listdir('/proc')):
        try:
            with open(f'/proc/{pid}/cmdline', 'rb') as f:
                cmd = f.read().replace(b'\0', b' ').decode(errors='ignore')
            name = next((n for k, n in PROCS.items() if k in cmd and 'perf_check' not in cmd), None)
            if not name:
                continue
            with open(f'/proc/{pid}/stat') as f:
                st = f.read().rsplit(')', 1)[1].split()
            ticks = int(st[11]) + int(st[12])      # utime + stime
            rss = int(st[21]) * os.sysconf('SC_PAGE_SIZE') / 2 ** 20
            t, m = out.get(name, (0, 0))
            out[name] = (t + ticks, m + rss)
        except (FileNotFoundError, ProcessLookupError, IndexError, ValueError):
            continue
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--duration', type=float, default=60.0)
    args = ap.parse_args()

    rtf, lock = [], threading.Lock()
    gz = GzNode()
    gz.subscribe(WorldStatistics, '/world/factory/stats',
                 lambda m: (lock.acquire(), rtf.append(m.real_time_factor), lock.release()))

    rclpy.init()
    node = rclpy.create_node('perf_check')
    stamps = {k: [] for k in TOPICS}
    for label, (topic, typ) in TOPICS.items():
        node.create_subscription(typ, topic, lambda _m, l=label: stamps[l].append(time.monotonic()),
                                 qos_profile_sensor_data)

    import os
    hz = os.sysconf('SC_CLK_TCK')
    ncpu = os.cpu_count()
    c0, p0, t0 = cpu_times(), proc_usage(), time.monotonic()
    mem = []
    while time.monotonic() - t0 < args.duration:
        rclpy.spin_once(node, timeout_sec=0.1)
        if not mem or time.monotonic() - mem[-1][0] > 1.0:
            mem.append((time.monotonic(), mem_used_mb()[0]))
    c1, p1, dt = cpu_times(), proc_usage(), time.monotonic() - t0

    cpu = 100 * (1 - (c1[1] - c0[1]) / (c1[0] - c0[0]))
    total_mb = mem_used_mb()[1]
    with lock:
        r = sorted(rtf)
    print(f'\n측정 {dt:.0f}초, CPU {ncpu}코어, 메모리 {total_mb / 1024:.1f} GB')
    print('| 항목 | 값 | 기준 |')
    print('|---|---|---|')
    if r:
        print(f'| RTF 평균 (최저 5 %) | {sum(r) / len(r):.2f} ({r[len(r) // 20]:.2f}) | ≥ 0.5 |')
    else:
        print('| RTF | 못 받음 (/world/factory/stats) | ≥ 0.5 |')
    for label, ts in stamps.items():
        rate = (len(ts) - 1) / (ts[-1] - ts[0]) if len(ts) > 1 else 0.0
        gaps = [b - a for a, b in zip(ts, ts[1:])]
        worst = f', 가장 긴 공백 {max(gaps) * 1000:.0f} ms' if gaps else ''
        print(f'| {label} | {rate:.1f} Hz{worst} | {"≥ 5 Hz" if "카메라" in label else "설정 10 Hz"} |')
    print(f'| CPU 전체 | {cpu:.0f} % (여유 {100 - cpu:.0f} %) | |')
    print(f'| 메모리 사용 (최대) | {max(m for _, m in mem) / 1024:.1f} GB / {total_mb / 1024:.1f} GB | |')
    for name in PROCS.values():
        if name in p1:
            used = (p1[name][0] - p0.get(name, (0, 0))[0]) / hz / dt * 100
            print(f'| └ {name} | CPU {used:.0f} % (1코어 = 100 %), 메모리 {p1[name][1] / 1024:.2f} GB | |')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
