#!/usr/bin/env python3
"""Operator view for the factory sorting cell."""
from concurrent.futures import ThreadPoolExecutor
import json
import os
import sys
from time import monotonic

import rclpy
from action_msgs.srv import CancelGoal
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
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String
from std_srvs.srv import Trigger


from sorting_agent import classify_read_only, parse_command


COLORS = {"BLUE": "파랑", "RED": "빨강", "GREEN": "초록", "YELLOW": "노랑"}
STATES = {"IDLE": "대기", "RUNNING": "분류 중", "PAUSED": "일시 정지",
          "STOPPED_FALLBACK": "정지 픽으로 전환", "DONE": "완료"}


class SortingWorkWindow(QWidget):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.bridge = CvBridge()
        self.future = None
        self.query_model = os.getenv("SORTING_AGENT_MODEL")
        self.query_key = os.getenv("ANTHROPIC_API_KEY")
        self.query_worker = ThreadPoolExecutor(max_workers=1) if self.query_model and self.query_key else None
        self.query_future = None
        self.carton = {}
        self.suction_check = {}
        self.pallet_snapshot = {}
        self.pallet_snapshot_at = float("-inf")
        self.confirmation = None
        self.fetch_update = {}
        self.inventory_at = float("-inf")
        self.carton_at = float("-inf")
        self.cancel = node.create_client(CancelGoal, "/sort_manager/cancel_fetch")
        self.start = node.create_client(StartSorting, "/sort_manager/start")
        self.stop = node.create_client(Trigger, "/sort_manager/stop")
        self.fetch = {color: node.create_client(Trigger, f"/sort_manager/fetch_{color.lower()}")
                      for color in COLORS}
        # WSLg window decorations can lack the Korean font used by Qt widgets.
        self.setWindowTitle("Sorting Work Panel")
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
        self.fetch_progress = QLabel("반출 작업 없음")
        info.addRow("반출 진행", self.fetch_progress)
        info.addRow("팔레트 재고", self.inventory)
        info.addRow("팔레트 상자 합계", self.weights)
        self.first_layer_status = QLabel("—")
        info.addRow("1단 반출 대기", self.first_layer_status)
        info.addRow("현재 상자", self.current_carton)
        info.addRow("상자별 흡착력 검사", self.suction)
        self.suction_capacity = QLabel("수신 대기")
        info.addRow("가용 흡착력 (Gazebo 설정)", self.suction_capacity)
        self.command = QLineEdit()
        self.command.setPlaceholderText("예: 현재 상자 무게 / 파랑 팔레트 총무게 / 파랑 전체 반출")
        self.command.returnPressed.connect(self.submit_command)
        ask = QPushButton("보내기")
        ask.clicked.connect(self.submit_command)
        query_row = QHBoxLayout()
        query_row.addWidget(self.command, 1)
        query_row.addWidget(ask)
        self.latest_image = None
        self.image = QLabel("RGB 영상 수신 대기")
        self.image.setAlignment(Qt.AlignCenter)
        self.image.setMinimumSize(320, 240)
        self.defect_image = QLabel()
        self.defect_image.setAlignment(Qt.AlignCenter)
        self.defect_caption = QLabel("최근 YOLO 불량 판정 · dent: 찌그러짐 / tear: 찢어짐")
        self.defect_caption.setAlignment(Qt.AlignCenter)
        defect_panel = QVBoxLayout()
        defect_panel.addWidget(self.defect_caption)
        defect_panel.addWidget(self.defect_image)
        self.defect_caption.hide()
        self.defect_image.hide()
        cameras = QHBoxLayout()
        cameras.addWidget(self.image, 1)
        cameras.addLayout(defect_panel)
        layout = QVBoxLayout(self)
        layout.addLayout(controls)
        layout.addLayout(info)
        layout.addLayout(query_row)
        layout.addWidget(self.notice)
        layout.addLayout(cameras, 1)

        status_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        image_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        node.create_subscription(String, "/sort_manager/fetch_status", self.show_fetch, status_qos)
        node.create_subscription(Inventory, "/inventory", self.show_inventory, status_qos)
        node.create_subscription(String, "/sort_manager/current_carton", self.show_carton, status_qos)
        node.create_subscription(String, "/sort_manager/pallet_weights", self.show_pallet_weights, status_qos)
        node.create_subscription(String, "/sorting_vacuum_pick/suction_check", self.show_suction, status_qos)
        node.create_subscription(Image, "/vision/gui_preview", self.receive_image, image_qos)
        node.create_subscription(CompressedImage, "/vision/defect_preview",
                                 self.receive_defect_preview, image_qos)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.poll)
        self.timer.start(10)
        self.preview_timer = QTimer(self)
        self.preview_timer.setTimerType(Qt.PreciseTimer)
        self.preview_timer.timeout.connect(self.show_image)
        self.preview_timer.start(67)

    def poll(self):
        if not rclpy.ok():
            QApplication.quit()
            return
        rclpy.spin_once(self.node, timeout_sec=0)
        if self.future is not None and self.future.done():
            try:
                result = self.future.result()
                if isinstance(result, CancelGoal.Response):
                    message = ("반출 취소를 요청했습니다."
                               if result.return_code == CancelGoal.Response.ERROR_NONE
                               else "해당 반출의 취소를 요청할 수 없습니다.")
                else:
                    message = result.message
                self.notice.setText(message)
            except Exception as error:
                self.notice.setText(str(error))
            self.future = None
        if self.query_future is not None and self.query_future.done():
            intent, color = self.query_future.result()
            self.query_future = None
            self.apply_command(intent, color)
        self.start_button.setEnabled(self.future is None and self.start.service_is_ready())
        self.stop_button.setEnabled(self.future is None and self.stop.service_is_ready())

    def send(self, service, request):
        if service.service_is_ready() and self.future is None:
            self.future = service.call_async(request)

    def show_inventory(self, message):
        self.inventory_at = monotonic()
        self.inventory_counts = dict(zip(COLORS, message.counts))
        state = STATES.get(message.sort_state, message.sort_state)
        self.state.setText(f"{state} · {message.processed}/{message.target}")
        self.inventory.setText("   ".join(
            f"{color} {count}개" for color, count in zip(COLORS.values(), message.counts)
        ))

    def show_carton(self, message):
        carton = json.loads(message.data)
        self.carton_at = monotonic()
        self.carton = carton
        if not carton:
            self.current_carton.setText("—")
            self.suction_check = {}
            self.update_suction()
            return
        color = COLORS[carton["color"]]
        track_id = carton["track_id"]
        track = "추적 ID 확인 중" if track_id is None else f"추적 ID {track_id}"
        self.current_carton.setText(
            f'{color} · {carton["model"]} · {track} · {carton["mass_kg"]:.2f} kg (Gazebo 설정값)'
        )
        self.update_suction()

    def show_pallet_weights(self, message):
        self.pallet_snapshot = json.loads(message.data)
        self.pallet_snapshot_at = monotonic()
        pallets = self.pallet_snapshot["pallets"]
        ready = [f'{label} {pallets[color]["count"]}개 · {self.weight_label(pallets[color])}'
                 for color, label in COLORS.items()
                 if pallets[color].get("first_layer_ready") and not pallets[color]["reserved"]]
        self.first_layer_status.setText(" / ".join(ready) if ready else "—")
        self.weights.setText("   ".join(
            f"{label} {self.weight_label(self.pallet_snapshot['pallets'][color])}"
            for color, label in COLORS.items()
        ))

    def show_suction(self, message):
        self.suction_check = json.loads(message.data)
        capacity = self.suction_check["capacity_n"]
        self.suction_capacity.setText("한도 미설정" if capacity is None else f"{capacity:.1f} N")
        self.update_suction()

    def update_suction(self):
        if not self.carton:
            self.suction.setText("—")
            return
        mass = self.carton["mass_kg"]
        check = self.suction_check
        required = check.get("required_n")
        # ROS topics may arrive in either order. Match both model and mass before showing a result.
        if (check.get("model") != self.carton["model"]
                or check.get("mass_kg") != mass or required is None):
            self.suction.setText(f"{mass:g} kg · 검사 대기")
            return
        if check["capacity_n"] is None:
            result = "한도 검사 꺼짐"
        else:
            result = "픽 허용" if check["permitted"] else "흡착력 부족 · 픽 차단"
        self.suction.setText(f"{mass:g} kg · 필요 흡착력 {required:.1f} N · {result}")

    @staticmethod
    def weight_label(pallet):
        total = pallet["total_kg"]
        return "무게 확인 중" if total is None else f"{total:.2f} kg"

    def show_fetch(self, message):
        self.fetch_update = json.loads(message.data)
        stage = self.fetch_update["stage"]
        stages = {
            "QUEUED": "현재 분류 완료 대기", "PARKING": "팔 대기 자세 이동", "STARTING": "반출 시작",
            "ACCEPTED": "반출 승인됨", "TO_ZONE": "구역 이동",
            "ALIGN": "정렬", "LIFT": "팔레트 들기", "LEAVE_ZONE": "구역 출발",
            "TO_OUTBOUND": "출고장 이동", "DROP": "내려놓기", "RETURN": "복귀",
            "PAUSED_SAFETY": "안전 정지", "DONE": "완료", "FAILED": "실패",
            "CANCEL_REQUESTED": "취소 요청됨", "CANCEL_REJECTED": "취소 거절",
            "CANCELED": "취소 완료 · 팔레트 확인 필요",
        }
        self.fetch_progress.setText(f'{COLORS[self.fetch_update["color"]]} · {stages.get(stage, stage)}')

    def submit_command(self):
        text = self.command.text()
        self.command.clear()
        intent, color = parse_command(text)
        if (intent == "reject" and self.query_worker is not None and text.strip()
                and not any(word in text for word in ("반출", "출고", "가져와", "취소", "실행"))):
            # Model responses can only select read operations. Actuation remains
            # behind the explicit command grammar and the approval dialog.
            if self.query_future is None:
                self.query_future = self.query_worker.submit(
                    classify_read_only, text, self.query_model, self.query_key,
                )
                self.notice.setText("조회 요청을 해석하고 있습니다.")
            return
        self.apply_command(intent, color)

    def apply_command(self, intent, color):
        if intent == "request_fetch":
            self.confirm_fetch(color)
        elif intent == "cancel_fetch":
            active = {"TO_ZONE", "ALIGN", "LIFT", "LEAVE_ZONE", "TO_OUTBOUND", "DROP",
                      "RETURN", "PAUSED_SAFETY", "ACCEPTED", "CANCEL_REJECTED"}
            if self.confirmation is not None or self.fetch_update.get("stage") not in active:
                self.notice.setText("취소할 수 있는 반출 작업이 없습니다.")
                return
            goal_id = self.fetch_update.get("goal_id")
            answer = QMessageBox.question(self, "취소 확인", "현재 반출을 취소할까요?",
                                          QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
            if answer == QMessageBox.Yes and goal_id and self.fetch_update.get("goal_id") == goal_id:
                request = CancelGoal.Request()
                request.goal_info.goal_id.uuid = goal_id
                self.send(self.cancel, request)
        elif intent == "get_fetch_status":
            if color and self.fetch_update.get("color") != color:
                self.notice.setText("해당 색상의 반출 기록이 없습니다.")
            else:
                self.notice.setText(self.fetch_progress.text())
        elif intent == "get_inventory":
            if monotonic() - self.inventory_at > 3:
                self.notice.setText("최신 재고 수신 대기 중입니다.")
            elif color:
                self.notice.setText(f"{COLORS[color]} {self.inventory_counts[color]}개")
            else:
                self.notice.setText(self.inventory.text())
        elif intent == "pallet_weight":
            if color is None:
                self.notice.setText("팔레트 색상을 지정해 주세요.")
                return
            if monotonic() - self.pallet_snapshot_at > 3:
                self.notice.setText("최신 팔레트 재고 수신 대기 중입니다.")
                return
            pallet = self.pallet_snapshot["pallets"][color]
            masses = ", ".join(f"{mass:g} kg" for mass in pallet["masses_kg"])
            self.notice.setText(
                f'{COLORS[color]} {pallet["count"]}개 · 상자 합계 {self.weight_label(pallet)}'
                f' · {masses or "상자별 무게 없음"} (Gazebo 설정값)')
        elif intent in ("carton_weight", "visual_carton_weight"):
            if (self.carton and monotonic() - self.carton_at <= 3
                    and (color is None or color == self.carton["color"])):
                if intent == "visual_carton_weight" and self.carton["track_id"] is None:
                    self.notice.setText("화면 속 상자의 추적 ID를 아직 확인하지 못했습니다.")
                    return
                self.notice.setText(self.current_carton.text())
            else:
                self.notice.setText("요청과 일치하는 현재 상자가 확인되지 않았습니다.")
        else:
            self.notice.setText("재고·무게 조회 또는 한 색 전체 반출, 반출 상태·취소를 요청해 주세요.")

    def available_pallet(self, color):
        if monotonic() - self.pallet_snapshot_at > 3:
            return None
        pallet = self.pallet_snapshot["pallets"][color]
        if (pallet["count"] and pallet["model"] and pallet["total_kg"] is not None
                and self.pallet_snapshot["outbound_free"] > 0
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
        dialog.setWindowTitle("1단 완료 팔레트 반출 확인" if pallet.get("first_layer_ready")
                              else "팔레트 반출 확인")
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

    def receive_defect_preview(self, message):
        pixmap = QPixmap()
        if not pixmap.loadFromData(bytes(message.data), "JPEG"):
            return
        # Keep the exact inspection frame visible beside the live camera.
        self.defect_image.setPixmap(
            pixmap.scaled(360, 270, Qt.KeepAspectRatio, Qt.SmoothTransformation))
        self.defect_caption.show()
        self.defect_image.show()

    def receive_image(self, message):
        # Drop stale previews before conversion so image traffic does not
        # make the operator controls wait behind frame rendering.
        self.latest_image = message

    def show_image(self):
        message = self.latest_image
        if message is None:
            return
        self.latest_image = None
        try:
            pixels = self.bridge.imgmsg_to_cv2(message, desired_encoding="rgb8")
        except CvBridgeError as error:
            self.image.setText(f"영상 변환 실패 ({error})")
            return
        height, width = pixels.shape[:2]
        source = QImage(pixels.data, width, height, pixels.strides[0], QImage.Format_RGB888)
        self.image.setPixmap(QPixmap.fromImage(source).scaled(
            self.image.size(), Qt.KeepAspectRatio, Qt.FastTransformation))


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
        window.preview_timer.stop()
        if window.query_worker is not None:
            window.query_worker.shutdown(wait=False, cancel_futures=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
