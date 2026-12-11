"""돌아다니는 사람 3명 사이를 지게차가 순회할 때의 안전 측정 (걷는 사람: factory_gazebo/plugins/people_controller.py).

지게차를 출고장 앞·통로·동쪽·대기점으로 계속 보내면서, 정한 간격마다 '돌발 보행자'를 요청한다.
  안전 정지 = /safety/stop이 true로 바뀐 횟수, 급정지 = 그때 속도가 0.3 m/s보다 빨랐던 것
  최소 간격 = 지게차 외곽(1.6 × 0.6 m) ~ 사람(반지름 0.25 m 원) 거리 (Gazebo 실제 위치)
  충돌      = 지게차가 0.1 m/s 넘게 움직이는 중에 간격 < 0, 접촉 = 속도와 무관하게 간격 < 0 (다른 안전 시험과 같은 정의)

사용
  ros2 launch forklift_navigation sim_nav.launch.py with_person:=true            # 터미널 1
  python3 src/safety_monitor/scripts/people_check.py --minutes 10 --surprise 60 [-o 결과.json] [--shots 폴더]
"""
import argparse
import json
import math
import os
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import PoseArray
from nav2_simple_commander.robot_navigator import BasicNavigator
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import Image
from std_msgs.msg import Empty, String
from factory_interfaces.msg import SafetyAlert

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from safety_check import Watch, clearance, pose_msg  # noqa: E402

TOUR = [('동쪽 위', 0.0, 4.3, 0.0), ('서쪽 위', -7.0, 3.0, math.pi), ('출고장 앞', -6.6, -0.5, math.pi),
        ('동쪽 아래', 0.0, -4.3, 0.0), ('분류 셀 앞', -2.8, -0.2, 0.0), ('대기점', -8.0, -4.0, 0.0)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--minutes', type=float, default=10, help='시뮬레이션 시간 [분]')
    ap.add_argument('--surprise', type=float, default=60, help='돌발 요청 간격 [초], 0이면 안 함')
    ap.add_argument('-o', default='', help='결과 JSON 파일')
    ap.add_argument('--shots', default='', help='사건 순간 지게차 카메라 사진을 저장할 폴더')
    a = ap.parse_args()
    rclpy.init()
    w = Watch()
    people, events, frame = [], [], [None]
    w.create_subscription(PoseArray, '/people/poses',
                          lambda m: people.__setitem__(slice(None), [(p.position.x, p.position.y) for p in m.poses]), 10)
    w.create_subscription(String, '/people/event', lambda m: events.append((w.state()[3] if w.state() else 0, m.data)), 10)
    w.create_subscription(Image, '/safety/pose_image', lambda m: frame.__setitem__(0, m), 2)
    fallen = []
    w.create_subscription(SafetyAlert, '/safety/alert',
                          lambda m: fallen.append(m.message) if m.type == 'PERSON_FALLEN' else None, 10)
    ask = w.create_publisher(Empty, '/people/surprise', 10)
    ex = SingleThreadedExecutor()
    ex.add_node(w)
    threading.Thread(target=ex.spin, daemon=True).start()
    nav = BasicNavigator('people_check_nav')
    nav._waitForNodeToActivate('bt_navigator')
    t_wait = time.time()
    while (w.state() is None or not people) and time.time() - t_wait < 20:
        time.sleep(0.2)
    if w.state() is None or not people:
        sys.exit('지게차나 사람 위치를 못 받음 (with_person:=true로 띄웠는지 확인)')
    nav.setInitialPose(pose_msg(nav, *w.state()[:3]))
    time.sleep(3)

    t0 = w.state()[3]
    wall0, last_ask, n_ev, n_stop, k, shots = time.time(), t0, 0, len(w.stop_events), 0, 0
    goal_ok = goal_fail = 0
    stops, close, low, hit, touch = [], [], 9.0, 0, 0
    touching, v_hist = False, []
    dist, prev = 0.0, None
    near_t, near_fast, near_v, last_t = 0.0, 0.0, 0.0, t0      # 1 m 안에 사람이 있던 시간, 그중 0.5 m/s 넘게 달린 시간, 최고 속도
    if a.shots:
        os.makedirs(a.shots, exist_ok=True)

    def shot(name):
        nonlocal shots
        m = frame[0]
        if not a.shots or m is None:
            return
        import numpy as np
        from PIL import Image as PILImage
        img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step // 3, 3)[:, :m.width]
        PILImage.fromarray(img[:, :, ::-1] if m.encoding == 'bgr8' else img).save(
            os.path.join(a.shots, f'{shots:03d}_{name}.png'))
        shots += 1

    nav.goToPose(pose_msg(nav, *TOUR[0][1:]))
    t_goal = t0
    shot_at = None
    while True:
        s = w.state()
        x, y, yaw, t, v = s
        if t - t0 > a.minutes * 60:
            break
        if prev:
            dist += math.hypot(x - prev[0], y - prev[1])
        prev = (x, y)
        v_hist = [h for h in v_hist if t - h[0] < 0.8] + [(t, v)]
        gaps = [clearance(x, y, yaw, *p) for p in list(people)]
        g = min(gaps)
        low = min(low, g)
        if g < 1.0:
            near_t, near_fast, near_v = near_t + t - last_t, near_fast + (t - last_t) * (v > 0.5), max(near_v, v)
        last_t = t
        if g < 0 and not touching:
            touching = True
            touch += 1
            hit += v > 0.1
            close.append({'t': round(t - t0, 1), 'gap': round(g, 2), 'v': round(v, 2)})
            print(f'  {t - t0:6.1f}s !! 닿음: 간격 {g:.2f} m, 지게차 {v:.2f} m/s', flush=True)
            shot('닿음')
        elif g > 0.1:
            touching = False
        for st, on in w.stop_events[n_stop:]:
            if on:
                v0 = max(h[1] for h in v_hist)
                stops.append({'t': round(st - t0, 1), 'v': round(v0, 2), 'gap': round(g, 2)})
                print(f'  {st - t0:6.1f}s 안전 정지: 직전 속도 {v0:.2f} m/s, 사람과 {g:.2f} m', flush=True)
                shot_at = t + 0.5
        n_stop = len(w.stop_events)
        if shot_at and t > shot_at:
            shot('안전정지')
            shot_at = None
        for te, e in events[n_ev:]:
            print(f'  {te - t0:6.1f}s {e}', flush=True)
        n_ev = len(events)
        if a.surprise and t - last_ask > a.surprise:
            last_ask = t
            ask.publish(Empty())
        if nav.isTaskComplete() or t - t_goal > 180:
            ok = math.hypot(x - TOUR[k][1], y - TOUR[k][2]) < 0.5
            goal_ok, goal_fail = goal_ok + ok, goal_fail + (not ok)
            print(f'  {t - t0:6.1f}s {TOUR[k][0]} {"도착" if ok else "실패"} ({t - t_goal:.0f}초)', flush=True)
            k = (k + 1) % len(TOUR)
            nav.goToPose(pose_msg(nav, *TOUR[k][1:]))
            t_goal = t
        time.sleep(0.02)
    nav.cancelTask()
    text = [e for _, e in events]
    hard = [q for q in stops if q['v'] > 0.3]
    out = {'minutes': a.minutes, 'rtf': round((w.state()[3] - t0) / (time.time() - wall0), 2), 'distance_m': round(dist, 1),
           'goals_ok': goal_ok, 'goals_fail': goal_fail, 'stops': len(stops), 'hard_stops': len(hard),
           'surprise': sum('뛰어듦' in e for e in text), 'surprise_cancel': sum('취소' in e for e in text),
           'saw_and_stopped': sum('보고 멈춤' in e for e in text), 'careless': sum('한눈팔다' in e for e in text),
           'min_gap_m': round(low, 2), 'near_s': round(near_t, 1), 'near_fast_s': round(near_fast, 1), 'near_vmax': round(near_v, 2),
           'fallen_alerts': len(fallen), 'contact': touch, 'collision': hit, 'contacts': close, 'stop_list': stops}
    print(f'\n== 요약 ({a.minutes:g}분, RTF {out["rtf"]}) ==')
    print(f'주행        : {dist:.0f} m, 도착 {goal_ok} / 실패 {goal_fail}')
    print(f'사람        : 보고 멈춤 {out["saw_and_stopped"]}회, 한눈팔다 놀람 {out["careless"]}회, 돌발 {out["surprise"]}회 (취소 {out["surprise_cancel"]})')
    print(f'안전 정지   : {len(stops)}회 (그중 0.3 m/s 넘게 달리다 급정지 {len(hard)}회)')
    print(f'사람 1 m 안 : {near_t:.0f}초, 그중 0.5 m/s 넘게 {near_fast:.1f}초 (최고 {near_v:.2f} m/s), 쓰러짐 경보 {len(fallen)}번')
    print(f'최소 간격   : {low:.2f} m, 접촉 {touch}회, 충돌 {hit}회')
    if a.o:
        with open(a.o, 'w') as f:
            json.dump(out, f, ensure_ascii=False, indent=1)
    sys.stdout.flush()
    os._exit(0)


if __name__ == '__main__':
    main()
