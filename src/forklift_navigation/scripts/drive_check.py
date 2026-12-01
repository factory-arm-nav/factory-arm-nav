"""저장한 지도로 주행 확인: zone_poses.yaml의 주요 지점을 차례로 가고, 도착 오차를 Gazebo 실제 위치로 잰다.

사용
  # 터미널 1 (지게차 크기 외곽이 기본)
  ros2 launch forklift_navigation sim_nav.launch.py
  # 터미널 2
  python3 src/forklift_navigation/scripts/drive_check.py

도착 오차 = 목표 자세와 Gazebo 속 로봇 실제 자세의 차이 (AMCL 추정값이 아님).
위치 추정 오차 = AMCL 추정 위치와 Gazebo 실제 위치의 차이 (실패 원인이 위치 추정인지 주행인지 구분용).
KPI 기준(README 7절): 도착 오차 ≤ 10 cm / 5°. 단, Nav2 목표 허용 오차 기본값이 25 cm라
여기서는 "Nav2 주행이 되는가"를 보고, 정밀 정렬은 팔레트 접근 단계에서 따로 맞춘다.
"""
import math
import os
import subprocess
import sys
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from tf2_ros import Buffer, TransformListener

def _robot_model():
    """Gazebo에 있는 로봇 이름: 지게차 모델이 있으면 forklift, 없으면 TurtleBot3."""
    out = subprocess.run(['gz', 'model', '--list'], capture_output=True, text=True).stdout
    return 'forklift' if '- forklift' in out else 'turtlebot3_waffle'
GOAL_TIMEOUT_S = 150.0

with open(os.path.join(get_package_share_directory('factory_gazebo'), 'config', 'zone_poses.yaml')) as f:
    ZONE = yaml.safe_load(f)

def goals():
    """(이름, x, y, yaw) 목록: 팔레트 4곳 진입 직전 → 출고장 1·4번 칸 앞 → 대기점."""
    out = []
    for color in ('BLUE', 'YELLOW', 'RED', 'GREEN'):
        d = ZONE['pallets'][color]['pre_dock']
        out.append((f'{color} 팔레트 진입 직전', d['x'], d['y'], d['yaw']))
    ob = ZONE['outbound']
    for i in (0, 3):
        out.append((f'출고장 {i + 1}번 칸 앞', ob['pre_drop_x'], ob['slots'][i]['y'], ob['pre_drop_yaw']))
    s = ZONE['standby']
    out.append(('대기점', s['x'], s['y'], s['yaw']))
    return out

def gz_pose(model):
    """Gazebo 속 모델의 실제 (x, y, yaw)."""
    txt = subprocess.run(['gz', 'model', '-m', model, '-p'], capture_output=True, text=True).stdout
    nums = [ln.strip().strip('[]').split() for ln in txt.splitlines() if ln.strip().startswith('[')]
    x, y = float(nums[0][0]), float(nums[0][1])
    yaw = float(nums[1][2])
    return x, y, yaw

def pose_msg(nav, x, y, yaw):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x, p.pose.position.y = x, y
    p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return p

def wait_localized(nav, tf_buf, x, y, yaw, timeout=40.0):
    """Nav2가 쓰는 로봇 위치(map → base_link)가 대기점 근처(0.3 m)로 잡힐 때까지 기다림.
    AMCL이 좌표 변환을 늦게 내면 Nav2가 (0, 0)에서 출발해 버리는 문제가 있었음(2026-12-01)."""
    t0 = time.time()
    last_send = -100.0
    while time.time() - t0 < timeout:
        if time.time() - last_send > 5.0:
            nav.setInitialPose(pose_msg(nav, x, y, yaw))
            last_send = time.time()
        try:
            t = tf_buf.lookup_transform('map', 'base_link', rclpy.time.Time())
            tx, ty = t.transform.translation.x, t.transform.translation.y
            if math.hypot(tx - x, ty - y) < 0.3:
                print(f'위치 확인: Nav2가 보는 로봇 위치 ({tx:.2f}, {ty:.2f}), {time.time() - t0:.1f}초', flush=True)
                return True
        except Exception:
            pass
        rclpy.spin_once(nav, timeout_sec=0.2)
    return False

def angle_diff(a, b):
    return math.degrees(math.atan2(math.sin(a - b), math.cos(a - b)))

def main():
    rclpy.init()
    nav = BasicNavigator()
    tf_buf = Buffer()
    TransformListener(tf_buf, nav)
    amcl = {}
    nav.create_subscription(PoseWithCovarianceStamped, 'amcl_pose',
                            lambda m: amcl.__setitem__('p', m.pose.pose), 10)

    nav.waitUntilNav2Active()
    sb = ZONE['standby']
    if not wait_localized(nav, tf_buf, sb['x'], sb['y'], sb['yaw']):
        print('❌ 40초 안에 위치가 대기점으로 잡히지 않음 — 중단')
        return 1

    robot = _robot_model()
    print(f'로봇 모델: {robot}', flush=True)
    rows, ok = [], 0
    for name, x, y, yaw in goals():
        nav.goToPose(pose_msg(nav, x, y, yaw))
        t0 = time.time()
        while not nav.isTaskComplete():
            if time.time() - t0 > GOAL_TIMEOUT_S:
                nav.cancelTask()
                break
            time.sleep(0.5)
        res = nav.getResult()
        dt = time.time() - t0
        for _ in range(5):
            rclpy.spin_once(nav, timeout_sec=0.1)   # 최신 amcl_pose 받기
        gx, gy, gyaw = gz_pose(robot)
        dist = math.hypot(gx - x, gy - y) * 100
        dang = angle_diff(gyaw, yaw)
        loc = float('nan')
        if 'p' in amcl:
            loc = math.hypot(amcl['p'].position.x - gx, amcl['p'].position.y - gy) * 100
        good = res == TaskResult.SUCCEEDED
        ok += good
        rows.append((name, good, dt, dist, dang, loc))
        print(f"{'✅' if good else '❌'} {name:<16} {dt:5.1f}초  도착 오차 {dist:5.1f} cm / {dang:+6.1f}°  "
              f"위치 추정 오차 {loc:5.1f} cm  ({res.name})", flush=True)

    print(f'\n도착 {ok}/{len(rows)}')
    if ok:
        g = [r for r in rows if r[1]]
        print(f'성공한 곳 기준 도착 오차 평균 {sum(r[3] for r in g) / len(g):.1f} cm (최대 {max(r[3] for r in g):.1f}), '
              f'방향 평균 {sum(abs(r[4]) for r in g) / len(g):.1f}° (최대 {max(abs(r[4]) for r in g):.1f}°)')
    locs = [r[5] for r in rows if r[5] == r[5]]
    if locs:
        print(f'위치 추정 오차(AMCL vs 실제) 평균 {sum(locs) / len(locs):.1f} cm, 최대 {max(locs):.1f} cm')
    nav.destroy_node()
    rclpy.shutdown()
    return 0 if ok == len(rows) else 1

if __name__ == '__main__':
    sys.exit(main())
