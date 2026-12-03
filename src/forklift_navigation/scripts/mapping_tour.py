"""지도 만들기 자동 순회: slam:=True로 띄운 상태에서 Nav2로 방 안 여러 지점을 차례로 돈다.

사용
  # 터미널 1
  ros2 launch forklift_navigation sim_nav.launch.py slam:=True robot:=turtlebot robot_size:=turtlebot
  # 터미널 2 (Nav2가 활성화된 뒤)
  python3 src/forklift_navigation/scripts/mapping_tour.py
  # 끝나면 지도 저장
  bash src/forklift_navigation/scripts/save_map.sh

좌표는 world 기준(원점 = 로봇팔 베이스)으로 적는다.
매핑 중에는 지도 원점이 로봇 시작점(대기점)이라, 보낼 때 대기점만큼 빼서 지도 좌표로 바꾼다.
"""
import os
import sys
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

# 대기점(시작 위치) = zone_poses.yaml standby
_zone = os.path.join(get_package_share_directory('factory_gazebo'), 'config', 'zone_poses.yaml')
with open(_zone) as _f:
    _standby = yaml.safe_load(_f)['standby']
START_X, START_Y = _standby['x'], _standby['y']

# 순회 지점 (world 좌표, x, y). 방 16 × 16 m, 라이다 사거리 3.5 m → 방 전체가 보이도록,
# 장애물에서 1 m 이상 떨어진 곳으로 고름
WAYPOINTS = [
    (-8.5, -2.0),   # 출고장 아래쪽
    (-8.5, 2.5),    # 출고장 위쪽
    (-7.5, 5.2),    # 북서쪽 기둥 옆 (방 넓힌 뒤 추가)
    (-6.0, 4.0),    # 북서쪽 랙 앞
    (-2.0, 4.0),    # 북쪽 통로 가운데
    (-2.0, 6.2),    # 북쪽 보행자 통로 (랙 앞)
    (0.0, 3.2),     # 왼쪽 통로 (P1 파랑 진입점 위)
    (2.2, 4.0),     # 컨베이어 투입부 뒤
    (5.0, 4.0),     # 북동쪽 끝
    (3.2, 0.0),     # 사무실 앞 (컨베이어 바깥쪽)
    (5.0, -4.0),    # 남동쪽 끝
    (2.0, -4.0),    # 불량함 아래
    (0.0, -3.2),    # 오른쪽 통로 (P4 노랑 진입점 아래)
    (-2.0, -4.0),   # 남쪽 통로 가운데
    (-2.0, -6.2),   # 남쪽 보행자 통로 (랙 앞)
    (-6.0, -4.0),   # 남서쪽 랙 앞
    (-7.5, -5.2),   # 남서쪽 기둥 옆
    (-2.6, 0.0),    # 뒤쪽 통로 (P2·P3 진입점)
    (START_X, START_Y),  # 대기점으로 복귀
]
GOAL_TIMEOUT_S = 120.0


def to_map_pose(nav: BasicNavigator, x: float, y: float) -> PoseStamped:
    """world 좌표 → 매핑 중 지도 좌표(로봇 시작점이 원점)."""
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x = x - START_X
    p.pose.position.y = y - START_Y
    p.pose.orientation.w = 1.0
    return p


def main() -> int:
    rclpy.init()
    nav = BasicNavigator()
    # 매핑 모드에는 AMCL이 없으므로 주행 노드(bt_navigator) 활성만 기다린다
    nav._waitForNodeToActivate('bt_navigator')

    ok = 0
    for i, (x, y) in enumerate(WAYPOINTS, 1):
        nav.goToPose(to_map_pose(nav, x, y))
        t0 = time.time()
        while not nav.isTaskComplete():
            if time.time() - t0 > GOAL_TIMEOUT_S:
                nav.cancelTask()
                break
            time.sleep(0.5)
        result = nav.getResult()
        dt = time.time() - t0
        mark = '✅' if result == TaskResult.SUCCEEDED else '❌'
        ok += result == TaskResult.SUCCEEDED
        print(f'[{i:2d}/{len(WAYPOINTS)}] {mark} world ({x:+.1f}, {y:+.1f})  {dt:5.1f}초  {result.name}', flush=True)

    print(f'완료: {ok}/{len(WAYPOINTS)} 지점 도착')
    nav.destroy_node()
    rclpy.shutdown()
    return 0 if ok >= len(WAYPOINTS) - 3 else 1


if __name__ == '__main__':
    sys.exit(main())
