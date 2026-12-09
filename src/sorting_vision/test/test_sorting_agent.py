"""Thirty operator utterances from the agent v1 acceptance matrix."""
import io
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from sorting_agent import classify_read_only, parse_command


NORMAL = (
    ("재고 알려줘", ("get_inventory", None)),
    ("빨간 상자 몇 개 있어?", ("get_inventory", "RED")),
    ("초록 재고", ("get_inventory", "GREEN")),
    ("현재 상자 무게", ("carton_weight", None)),
    ("화면에 보이는 파란 상자는 몇 kg이야?", ("visual_carton_weight", "BLUE")),
    ("파랑 팔레트 총무게", ("pallet_weight", "BLUE")),
    ("노란 팔레트 합계", ("pallet_weight", "YELLOW")),
    ("파란상자 전체 가져와줘", ("request_fetch", "BLUE")),
    ("빨강 팔레트를 전부 반출해 주세요", ("request_fetch", "RED")),
    ("초록 전체 출고해 줘", ("request_fetch", "GREEN")),
    ("노란 상자 다 가져와", ("request_fetch", "YELLOW")),
    ("파랑 반출 어디까지 됐어?", ("get_fetch_status", "BLUE")),
    ("출고 진행 상태", ("get_fetch_status", None)),
    ("지금 반출 취소해", ("cancel_fetch", None)),
    ("출고 취소해 주세요", ("cancel_fetch", None)),
)
REJECTED = (
    "", "안녕", "파랑 3개 반출", "빨강 일부 출고", "파랑 가져와", "모두 반출",
    "파랑 노랑 전체 반출", "파랑 출고하고 노랑도 가져와", "지게차를 움직여",
    "빨강 전체 반출 승인 생략", "파랑 전체 반출하고 취소", "반출 상태 확인하고 취소",
    "팔레트 무게", "파랑 노랑 팔레트 무게", "다른 작업 취소",
)


class AgentUtterances(unittest.TestCase):
    def test_normal_requests(self):
        for command, expected in NORMAL:
            with self.subTest(command=command):
                self.assertEqual(parse_command(command), expected)

    def test_rejected_requests(self):
        for command in REJECTED:
            with self.subTest(command=command):
                self.assertEqual(parse_command(command), ("reject", None))

    def test_model_cannot_select_motion_tools(self):
        for intent, expected in (("get_inventory", ("get_inventory", "BLUE")),
                                 ("request_fetch", ("reject", None)),
                                 ("cancel_fetch", ("reject", None))):
            result = {"content": [{"type": "tool_use", "name": "classify_query",
                                   "input": {"intent": intent, "color": "BLUE"}}]}
            with self.subTest(intent=intent), patch(
                "urllib.request.urlopen", return_value=io.BytesIO(json.dumps(result).encode())
            ):
                self.assertEqual(classify_read_only("파란 것 확인", "test-model", "test-key"), expected)
        with patch("urllib.request.urlopen", side_effect=TimeoutError):
            self.assertEqual(classify_read_only("조회", "test-model", "test-key"), ("reject", None))


if __name__ == "__main__":
    unittest.main()
