"""시뮬레이션 없이 도는 지게차 쪽 판단 규칙 시험 (ROS source 후):

  python3 -m pytest src/forklift_mission/test -q

- 인터록 decide(): D-114 통로 단위 막기, D-122 가장 가까운 통로만, 히스테리시스, 위치 모르면 전부 막기 (D-121)
- 에이전트 fetch_rule(): D-105 반출은 색 하나의 팔레트 전체만
"""
import math
from pathlib import Path
import sys
import unittest

import yaml

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'src' / 'forklift_mission'))
from forklift_mission.forklift_agent import fetch_rule          # noqa: E402
from forklift_mission.interlock_node import decide              # noqa: E402

Z = yaml.safe_load((ROOT / 'src' / 'factory_gazebo' / 'config' / 'zone_poses.yaml').read_text())['pallets']
ZONES = {c: (z['center']['x'], z['center']['y'], z['center']['yaw'], z['aisle']) for c, z in Z.items()}
DOWN, UP = -math.pi / 2, math.pi / 2


class InterlockTest(unittest.TestCase):
    def blocked(self, robot, held=(), release=None):
        return decide(robot, ZONES, 1.0, held, release)[0]

    def test_unknown_pose_blocks_everything(self):
        self.assertEqual(self.blocked(None), {'BLUE', 'RED', 'GREEN', 'YELLOW'})

    def test_far_robot_blocks_nothing(self):
        self.assertEqual(self.blocked((-8.0, -4.0, 0.0)), set())      # 대기점

    def test_left_aisle_blocks_only_blue(self):
        # 왼쪽 통로에서 −y로 들어오는 중: 포크 끝이 파랑 팔레트에 닿음
        self.assertEqual(self.blocked((0.0, 2.0, DOWN)), {'BLUE'})

    def test_right_aisle_blocks_only_yellow(self):
        self.assertEqual(self.blocked((0.0, -2.0, UP)), {'YELLOW'})

    def test_back_aisle_blocks_red_and_green_together(self):
        # 뒤쪽 통로는 빨강·초록이 같이 씀 → 하나에 다가가면 둘 다 막힘
        self.assertEqual(self.blocked((-1.9, 0.22, 0.0)), {'RED', 'GREEN'})

    def test_hysteresis_keeps_block_until_release_distance(self):
        robot = (0.0, 3.25, DOWN)                                    # 파랑까지 간격 약 1.2 m
        gap = decide(robot, ZONES, 1.0)[1]['BLUE']
        self.assertAlmostEqual(gap, 1.2, delta=0.02)
        self.assertEqual(self.blocked(robot), set())                 # 새로 막지는 않음
        self.assertEqual(self.blocked(robot, held={'BLUE'}, release=1.5), {'BLUE'})   # 막힌 건 1.5 m까지 유지
        self.assertEqual(self.blocked((0.0, 3.7, DOWN), held={'BLUE'}, release=1.5), set())


class FetchRuleTest(unittest.TestCase):
    def test_whole_pallet_of_one_color_is_allowed(self):
        for q, c in [('파란상자 전체 가져와줘', 'BLUE'), ('빨강 팔레트 반출해줘', 'RED'),
                     ('분류 안 하고 파랑만 출고해줘', 'BLUE'), ('분류하지 말고 파랑 출고해줘', 'BLUE'),
                     ('노란 상자 전부 출고장으로 옮겨줘', 'YELLOW'), ('초록 팔레트 통째로 가져와', 'GREEN')]:
            self.assertEqual(fetch_rule(q, c), '', q)

    def test_rejects(self):
        for q, c, why in [('파랑이랑 빨강 가져와', 'BLUE', '한 색'),
                          ('파란 상자 3개만 가져와', 'BLUE', '수량'),
                          ('노란 상자 두 개 빼줘', 'YELLOW', '수량'),
                          ('초록 반만 출고해', 'GREEN', '수량'),
                          ('전부 다 가져와', 'BLUE', '색을 정하지'),
                          ('파랑 반출하지 마', 'BLUE', '하지 말라'), ('파랑은 옮기지 말아줘', 'BLUE', '하지 말라'),
                          ('빨강은 안 가져와도 돼', 'RED', '하지 말라'), ('파랑 반출 취소해줘', 'BLUE', '하지 말라'),
                          ('파랑 반출하면 안 돼', 'BLUE', '하지 말라'),
                          ('빨강 팔레트 반출해줘', 'BLUE', '다른 색')]:
            self.assertIn(why, fetch_rule(q, c), q)


if __name__ == '__main__':
    unittest.main()
