#!/usr/bin/env python3
"""Operator view for the factory sorting cell."""
import json
import re
import sys
from time import monotonic

import rclpy
from cv_bridge import CvBridge, CvBridgeError
from factory_interfaces.msg import Inventory
from factory_interfaces.srv import StartSorting
from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QImage, QPixmap
from PyQt5.QtWidgets import (
    QApplication, QFormLayout, QHBoxLayout, QLabel, QLineEdit, QMessageBox, QPushButton,
    QSpinBox, QVBoxLayout, QWidget,
)
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import Trigger


COLORS = {"BLUE": "파랑", "RED": "빨강", "GREEN": "초록", "YELLOW": "노랑"}
COLOR_WORDS = {"BLUE": ("파랑", "파란", "청색"), "RED": ("빨강", "빨간", "적색"),
               "GREEN": ("초록", "녹색"), "YELLOW": ("노랑", "노란", "황색")}
STATES = {"IDLE": "대기", "RUNNING": "분류 중", "PAUSED": "일시 정지",
          "STOPPED_FALLBACK": "정지 픽으로 전환", "DONE": "완료"}


class SortingWorkWindow(QWidget):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.bridge = CvBridge()
        self.future = None
        self.carton = {}
        self.pallet_snapshot = {}
        self.pallet_snapshot_at = float("-inf")
        self.confirmation = None
        self.start = node.create_client(StartSorting, "/sort_manager/start")
        self.stop = node.create_client(Trigger, "/sort_manager/stop")
        self.fetch = {color: node.create_client(Trigger, f"/sort_manager/fetch_{color.lower()}")
                      for color in COLORS}
        self.setWindowTitle("상자 분류 업무 화면")
        self.resize(760, 620)

        self.quantity = QSpinBox()
        self.quantity.setRange(1, 32)
        self.start_button = QPushButton("시작")
        self.start_button.clicked.connect(
            lambda: self.send(self.start, StartSorting.Request(target_count=self.quantity.value())))
        self.stop_button = QPushButton("정지")
        self.stop_button.clicked.connect(lambda: self.send(self.stop, Trigger.Request()))
        controls = QHBoxLayout()
        controls.addWidget(QLabel("분류 수량"))
        controls.addWidget(self.quantity)
        controls.addWidget(self.start_button)
        controls.addWidget(self.stop_button)
        controls.addStretch()

        self.state = QLabel("분류 관리자 연결 대기")
        self.inventory = QLabel("—")
        self.weights = QLabel("—")
        self.current_carton = QLabel("—")
        self.suction = QLabel("—")
        self.notice = QLabel()
        info = QFormLayout()
        info.addRow("분류 상태", self.state)
        info.addRow("팔레트 재고", self.inventory)
        info.addRow("팔레트 상자 합계", self.weights)
        info.addRow("현재 상자", self.current_carton)
        info.addRow("가상 흡착력 검사", self.suction)
        self.command = QLineEdit()
        self.command.setPlaceholderText("예: 현재 상자 무게 / 파랑 팔레트 총무게 / 파랑 전체 반출")
        self.command.returnPressed.connect(self.submit_command)
        ask = QPushButton("보내기")
        ask.clicked.connect(self.submit_command)
        query_row = QHBoxLayout()
        query_row.addWidget(self.command, 1)
        query_row.addWidget(ask)
        self.image = QLabel("RGB 영상 수신 대기")
        self.image.setAlignment(Qt.AlignCenter)
        self.image.setMinimumSize(320, 240)
        layout = QVBoxLayout(self)
        layout.addLayout(controls)
        layout.addLayout(info)
        layout.addLayout(query_row)
        layout.addWidget(self.notice)
        layout.addWidget(self.image, 1)

        status_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        image_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        node.create_subscription(Inventory, "/inventory", self.show_inventory, status_qos)
        node.create_subscription(String, "/sort_manager/current_carton", self.show_carton, status_qos)
        node.create_subscription(String, "/sort_manager/pallet_weights", self.show_pallet_weights, status_qos)
        node.create_subscription(String, "/sorting_vacuum_pick/suction_check", self.show_suction, status_qos)
        node.create_subscription(Image, "/vision/debug_image", self.show_image, image_qos)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.poll)
        self.timer.start(25)

    def poll(self):
        if not rclpy.ok():
            QApplication.quit()
            return
        rclpy.spin_once(self.node, timeout_sec=0)
        if self.future is not None and self.future.done():
            try:
                self.notice.setText(self.future.result().message)
            except Exception as error:
                self.notice.setText(str(error))
            self.future = None
        self.start_button.setEnabled(self.future is None and self.start.service_is_ready())
        self.stop_button.setEnabled(self.future is None and self.stop.service_is_ready())

    def send(self, service, request):
        if service.service_is_ready() and self.future is None:
            self.future = service.call_async(request)

    def show_inventory(self, message):
        state = STATES.get(message.sort_state, message.sort_state)
        self.state.setText(f"{state} · {message.processed}/{message.target}")
        self.inventory.setText("   ".join(
            f"{color} {count}개" for color, count in zip(COLORS.values(), message.counts)
        ))

    def show_carton(self, message):
        carton = json.loads(message.data)
        self.carton = carton
        if not carton:
            self.current_carton.setText("—")
            return
        color = COLORS[carton["color"]]
        track_id = carton["track_id"]
        track = "추적 ID 확인 중" if track_id is None else f"추적 ID {track_id}"
        self.current_carton.setText(
            f'{color} · {carton["model"]} · {track} · {carton["mass_kg"]:.2f} kg (Gazebo 설정값)'
        )

    def show_pallet_weights(self, message):
        self.pallet_snapshot = json.loads(message.data)
        self.pallet_snapshot_at = monotonic()
        self.weights.setText("   ".join(
            f"{label} {self.weight_label(self.pallet_snapshot['pallets'][color])}"
            for color, label in COLORS.items()
        ))

    def show_suction(self, message):
        data = json.loads(message.data)
        required, capacity = data["required_n"], data["capacity_n"]
        if data["model"] is None:
            self.suction.setText("—")
            return
        if required is None:
            self.suction.setText("상자 무게 확인 중")
            return
        result = ("검사 꺼짐" if capacity is None
                  else f"가용 {capacity:.1f} N · {'허용' if data['permitted'] else '차단'}")
        self.suction.setText(f"{data['model']} · 필요 {required:.1f} N · {result}")

    @staticmethod
    def weight_label(pallet):
        total = pallet["total_kg"]
        return "무게 확인 중" if total is None else f"{total:.2f} kg"

    def submit_command(self):
        text = self.command.text().strip()
        self.command.clear()
        colors = [color for color, words in COLOR_WORDS.items() if any(word in text for word in words)]
        if any(word in text for word in ("반출", "출고", "가져와")):
            # Require one explicit whole-pallet request before offering approval.
            bounded = re.fullmatch(
                r"\s*(파랑|파란|청색|빨강|빨간|적색|초록|녹색|노랑|노란|황색)\s*"
                r"(?:상자|팔레트)?\s*(?:를|을)?\s*(?:전체|전부|다)\s*"
                r"(?:반출|출고|가져와)\s*(?:해\s*줘|해|줘|주세요)?[.!]?\s*", text,
            )
            if len(colors) != 1 or not bounded:
                self.notice.setText("한 색 전체만 요청할 수 있습니다. 예: 파랑 전체 반출")
                return
            self.confirm_fetch(colors[0])
        elif "팔레트" in text or "총무게" in text or "합계" in text:
            if len(colors) != 1:
                self.notice.setText("색상과 팔레트를 지정해 주세요. 예: 파랑 팔레트 총무게")
                return
            if monotonic() - self.pallet_snapshot_at > 3:
                self.notice.setText("최신 팔레트 재고 수신 대기 중입니다.")
                return
            color = colors[0]
            pallet = self.pallet_snapshot["pallets"][color]
            self.notice.setText(
                f'{COLORS[color]} {pallet["count"]}개 · 상자 합계 {self.weight_label(pallet)} (Gazebo 설정값)')
        elif "무게" in text or "kg" in text:
            if self.carton:
                self.notice.setText(self.current_carton.text())
            else:
                self.notice.setText("현재 확인된 상자가 없습니다.")
        else:
            self.notice.setText("현재 상자 무게, 색별 팔레트 총무게, 한 색 전체 반출을 요청할 수 있습니다.")

    def available_pallet(self, color):
        if monotonic() - self.pallet_snapshot_at > 3:
            return None
        pallet = self.pallet_snapshot["pallets"][color]
        if (pallet["count"] and pallet["model"] and self.pallet_snapshot["outbound_free"] > 0
                and not any(entry["reserved"] for entry in self.pallet_snapshot["pallets"].values())):
            return pallet
        return None

    def confirm_fetch(self, color):
        if self.confirmation is not None or self.future is not None:
            return
        pallet = self.available_pallet(color)
        if pallet is None or not self.fetch[color].service_is_ready():
            self.notice.setText("반출 가능한 팔레트나 출고장 상태를 확인할 수 없습니다.")
            return
        dialog = QMessageBox(self)
        dialog.setWindowTitle("팔레트 반출 확인")
        dialog.setText(
            f'{COLORS[color]} {pallet["count"]}개 · 상자 합계 {self.weight_label(pallet)} (Gazebo 설정값)\n'
            "이 팔레트를 출고장으로 옮길까요?")
        dialog.setStandardButtons(QMessageBox.Yes | QMessageBox.No)
        dialog.setDefaultButton(QMessageBox.No)
        dialog.button(QMessageBox.Yes).setText("반출")
        dialog.button(QMessageBox.No).setText("취소")
        self.confirmation = dialog
        dialog.finished.connect(lambda answer: self.finish_confirmation(color, pallet, answer))
        dialog.setAttribute(Qt.WA_DeleteOnClose)
        dialog.open()

    def finish_confirmation(self, color, approved_pallet, answer):
        self.confirmation = None
        if answer != QMessageBox.Yes:
            return
        if self.available_pallet(color) != approved_pallet:
            self.notice.setText("반출 조건이 바뀌었습니다. 다시 조회하고 승인해 주세요.")
            return
        if not self.fetch[color].service_is_ready() or self.future is not None:
            self.notice.setText("반출 서비스를 사용할 수 없습니다. 다시 시도해 주세요.")
            return
        self.send(self.fetch[color], Trigger.Request())

    def show_image(self, message):
        try:
            pixels = self.bridge.imgmsg_to_cv2(message, desired_encoding="rgb8")
        except CvBridgeError as error:
            self.image.setText(f"영상 변환 실패 ({error})")
            return
        height, width = pixels.shape[:2]
        source = QImage(pixels.data, width, height, pixels.strides[0], QImage.Format_RGB888)
        self.image.setPixmap(QPixmap.fromImage(source).scaled(
            self.image.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))


def main():
    rclpy.init()
    app = QApplication(sys.argv[:1])
    node = rclpy.create_node("sorting_work_gui")
    window = SortingWorkWindow(node)
    window.show()
    try:
        return app.exec_()
    finally:
        window.timer.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
