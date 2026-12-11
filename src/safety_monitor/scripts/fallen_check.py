"""쓰러진 사람 감지 시험: 누운 사람을 열두 자세로 지게차 앞에 놓고 정지·쓰러짐 경보가 나오는지 본다.

  ./factory.sh start --forklift --no-gui            # 지게차는 대기점에 서 있는 상태
  python3 src/safety_monitor/scripts/fallen_check.py
"""
import math
import os
import sys
import tempfile
import threading
import time

import rclpy
from factory_interfaces.msg import SafetyAlert
from rclpy.executors import SingleThreadedExecutor

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from safety_check import Watch, gz_service, remove_person, still  # noqa: E402

# (앞 거리 m, 왼쪽 m, 머리가 향하는 쪽 rad: 0 = 지게차 반대쪽(발이 지게차 쪽), 1.57 = 왼쪽, 3.14 = 지게차 쪽). 짝수 번은 똑바로 누움, 홀수 번은 엎드림
CASES = [(2.8, 1.0, 0.0), (2.8, 0.0, 1.57), (2.8, 0.3, -1.57), (3.5, 0.8, 0.8), (4.0, 1.2, 0.0), (2.2, 1.2, 2.4),
         (2.8, 0.0, 0.0), (2.8, 0.0, 0.0), (3.3, 0.0, 3.14), (3.3, 0.0, 3.14), (3.5, -0.6, 1.57), (3.5, 0.6, -1.0)]


def main():
    rclpy.init()
    w, alerts = Watch(), []
    w.create_subscription(SafetyAlert, '/safety/alert', lambda m: alerts.append((w.state()[3], m.type, m.message)), 10)
    ex = SingleThreadedExecutor()
    ex.add_node(w)
    threading.Thread(target=ex.spin, daemon=True).start()
    time.sleep(3)
    stops = falls = 0
    for k, (d, lat, rot) in enumerate(CASES):
        x, y, yaw, t, _ = w.state()
        px = x + d * math.cos(yaw) - lat * math.sin(yaw)
        py = y + d * math.sin(yaw) + lat * math.cos(yaw)
        name = f'fallen_person_{k}'
        path = os.path.join(tempfile.gettempdir(), f'{name}.sdf')
        with open(path, 'w') as f:
            f.write(f'<?xml version="1.0"?><sdf version="1.9"><model name="{name}"><static>true</static>'
                    f'<pose>{px} {py} 0.15 0 {-1.5708 if k % 2 else 1.5708} {yaw + rot + (math.pi if k % 2 else 0)}</pose><link name="l"><visual name="v"><geometry><mesh>'
                    f'<uri>{still(f"worker_{k % 8 + 1}")}</uri></mesh></geometry></visual></link></model></sdf>')
        alerts.clear()
        gz_service('create', 'gz.msgs.EntityFactory', f'sdf_filename: "{path}" name: "{name}"')
        time.sleep(6)
        fell = [a for a in alerts if a[1] == 'PERSON_FALLEN']
        stops, falls = stops + bool(w.stop), falls + bool(fell)
        print(f'{k + 1}. 앞 {d} m 왼쪽 {lat} m 방향 {math.degrees(rot):.0f}° : 정지 {"예" if w.stop else "아니오"}, '
              + (f'쓰러짐 경보 {fell[0][0] - t:.1f}초 ({fell[0][2]})' if fell else f'쓰러짐 경보 없음 {alerts[:1]}'), flush=True)
        remove_person(name)
        time.sleep(4)
    print(f'== 정지 {stops}/{len(CASES)}, 쓰러짐 경보 {falls}/{len(CASES)}')
    os._exit(0)


if __name__ == '__main__':
    main()
