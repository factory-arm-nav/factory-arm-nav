"""지게차 VLM (제안서 docs/proposals/agent_role.md 9.2): 전방 카메라 한 장 + 질문 → Claude → 한국어 답.

  /forklift/camera/image_raw ──▶ [이 노드: 최신 한 장만 들고 있음]
  서비스 /forklift/ask_camera (factory_interfaces/AskCamera)  ← 에이전트(성민), 사건 기록(event_recorder)

규칙
  - 안전 정지에는 쓰지 않는다. 응답에 몇 초 걸림. 정지는 YOLO 자세추정 + 라이다(collision_monitor)가 맡음
  - 거리·시간 같은 숫자는 짐작하지 않는다. 요청의 context(센서 값)에 있는 숫자만 쓰게 프롬프트로 막음
  - 사진은 저장소 밖(~/.ros/factory_amr_nav/vlm/)에만 저장. API로는 시뮬레이션 화면만 보냄
  - 인증: ANTHROPIC_API_KEY 환경변수 또는 `ant auth login`. 없으면 서비스가 오류 글을 돌려줌 (노드는 켜져 있음)

카메라 (2026-12-09 사진으로 확인): 높이 약 1.32 m, 아래로 17°, 화각 가로 115°.
  통로·사람·앞쪽 팔레트·출고장은 잘 보임. 포크 끝은 화면 맨 아래 가운데에 약 20 px,
  든 팔레트는 맨 아래 가운데 갈색 판으로 약 40 px만 보임 → "들고 있는지"만 말할 수 있고 수평 여부는 모름

backend 파라미터
  claude  실제 API 호출 (기본)
  mock    API 없이 고정 답 (배선 시험용: 사진 저장·지연·오류 처리 확인)

sim time은 쓰지 않음 (time.monotonic). ultralytics처럼 anthropic도 가상환경에만 있어 .venv python으로 실행.
"""
import base64
import os
import threading
import time

import cv2
import numpy as np
import rclpy
from factory_interfaces.srv import AskCamera
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

DEFAULT_SAVE_DIR = os.path.expanduser('~/.ros/factory_amr_nav/vlm')

SYSTEM_PROMPT = """너는 공장 시뮬레이션(Gazebo)에서 일하는 자율주행 지게차의 전방 카메라를 보고 작업자 질문에 답하는 도우미다.

카메라: 지게차 마스트 위(높이 약 1.3 m), 앞을 보고 아래로 약 17° 기울어짐, 가로 화각 약 115°.
화면 맨 아래 가운데의 밝은 회색 작은 판 두 개는 지게차 자신의 포크 끝이다.
포크 위에 팔레트를 들고 있으면 화면 맨 아래 가운데에 갈색 판(팔레트 윗면)이 보인다. 이 각도로는 팔레트가 수평인지는 알 수 없다.

장면에 있는 것:
- 노란 띠: 보행자 통로와 횡단보도
- 파랑·빨강·초록·노랑 바닥 칸 위 갈색 판: 색별 팔레트 구역 (분류 로봇팔 주위)
- 짙은 회색 긴 상자: 컨베이어, 그 옆 검은 원기둥: 분류 로봇팔 받침대
- 보라색 테두리 칸 O1~O4: 출고장
- 회색 기둥, 파란 선반(랙), 벽

답하는 규칙:
1. 화면에 실제로 보이는 것만 말한다. 안 보이면 "지금 카메라에 보이지 않습니다"라고 한다.
2. 거리·속도·시간 같은 숫자는 짐작하지 않는다. "센서 정보"에 숫자가 있으면 그 값만 출처와 함께 쓴다 (예: "2.1 m(라이다)").
3. 센서 정보와 화면이 다르면 다르다고 말한다.
4. 한국어로 2~3문장, 결론 먼저.
5. 지게차를 움직이라는 요청은 거절하고, 관제 GUI나 반출 명령을 쓰라고 안내한다."""


class VlmCameraNode(Node):
    def __init__(self):
        super().__init__('forklift_vlm')
        self.declare_parameter('backend', 'claude')            # claude | mock
        self.declare_parameter('model', 'claude-opus-5-5')     # D-110
        self.declare_parameter('effort', 'low')                # 짧은 장면 설명이라 low (응답 시간 우선)
        self.declare_parameter('max_tokens', 4096)
        self.declare_parameter('timeout', 30.0)                # [s] API 한 번
        self.declare_parameter('max_image_age', 2.0)           # [s] 이보다 오래된 사진이면 "카메라 영상 없음"
        self.declare_parameter('save_dir', DEFAULT_SAVE_DIR)
        self.declare_parameter('jpeg_quality', 85)
        self.p = lambda n: self.get_parameter(n).value       # noqa: E731

        self.lock = threading.Lock()
        self.frame = None          # (BGR 배열, 받은 시각)
        self.client = None
        self.ask_lock = threading.Lock()   # API는 한 번에 하나만 (동시 질문은 차례로)
        os.makedirs(self.p('save_dir'), exist_ok=True)

        self.create_subscription(Image, '/forklift/camera/image_raw', self.on_image, qos_profile_sensor_data,
                                 callback_group=MutuallyExclusiveCallbackGroup())
        self.create_service(AskCamera, '/forklift/ask_camera', self.on_ask, callback_group=ReentrantCallbackGroup())
        self.get_logger().info(f'지게차 VLM 시작: /forklift/ask_camera (backend={self.p("backend")}, '
                               f'model={self.p("model")}, 사진 저장 {self.p("save_dir")})')

    def on_image(self, m):
        if m.encoding not in ('rgb8', 'bgr8'):
            return
        img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step // 3, 3)[:, :m.width]
        if m.encoding == 'rgb8':
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        with self.lock:
            self.frame = (img, time.monotonic())

    # ------------------------------------------------------------------ 서비스
    def on_ask(self, req, res):
        t0 = time.monotonic()
        with self.lock:
            frame = self.frame
        if frame is None or t0 - frame[1] > self.p('max_image_age'):
            res.success = False
            res.error = '카메라 영상 없음' + ('' if frame is None else f' (마지막 영상 {t0 - frame[1]:.1f}초 전)')
            res.latency = float(time.monotonic() - t0)
            self.get_logger().warn(f'VLM 질문 실패: {res.error}')
            return res
        img, stamp = frame
        res.image_age = float(t0 - stamp)
        ok, jpg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, int(self.p('jpeg_quality'))])
        path = os.path.join(self.p('save_dir'), time.strftime('%Y%m%d_%H%M%S') + f'_{int(t0 * 1000) % 1000:03d}.jpg')
        with open(path, 'wb') as f:
            f.write(jpg.tobytes())
        res.image_path = path

        with self.ask_lock:
            try:
                res.answer = self.ask(jpg.tobytes(), req.question.strip(), req.context.strip())
                res.success = True
            except VlmError as e:
                res.success, res.error = False, str(e)
            except Exception as e:   # 마지막 안전망: 어떤 오류에도 노드가 죽지 않고 오류 글을 돌려줌
                res.success, res.error = False, f'예상 못 한 오류: {type(e).__name__}: {e}'
        res.latency = float(time.monotonic() - t0)
        if res.success:
            self.get_logger().info(f'VLM ({res.latency:.1f}초) 질문 "{req.question}" → {res.answer}')
        else:
            self.get_logger().warn(f'VLM 실패 ({res.latency:.1f}초): {res.error}')
        return res

    def ask(self, jpg, question, context):
        if not question:
            raise VlmError('질문이 비어 있음')
        text = f'질문: {question}'
        if context:
            text = f'센서 정보: {context}\n' + text
        if self.p('backend') == 'mock':
            time.sleep(0.5)
            return f'[mock] 사진 {len(jpg) // 1024} KB 받음. 질문 "{question}"' + (f', 센서 정보 "{context}"' if context else '')
        return self.ask_claude(jpg, text)

    def ask_claude(self, jpg, text):
        try:
            import anthropic
        except ImportError:
            raise VlmError('anthropic 패키지 없음 (.venv에 설치, .venv python으로 실행해야 함)')
        try:
            if self.client is None:
                # 인증 정보는 환경변수 ANTHROPIC_API_KEY 또는 `ant auth login` 프로필에서 SDK가 찾음
                self.client = anthropic.Anthropic(timeout=float(self.p('timeout')), max_retries=1)
            # 모델이 답을 거절(refusal)하면 서버가 다른 모델로 다시 돌림 (fallbacks "default")
            msg = self.client.beta.messages.create(
                model=self.p('model'),
                max_tokens=int(self.p('max_tokens')),
                betas=['server-side-fallback-2026-07-01'],
                fallbacks='default',
                output_config={'effort': self.p('effort')},
                system=SYSTEM_PROMPT,
                messages=[{'role': 'user', 'content': [
                    {'type': 'image', 'source': {'type': 'base64', 'media_type': 'image/jpeg',
                                                 'data': base64.standard_b64encode(jpg).decode('ascii')}},
                    {'type': 'text', 'text': text},
                ]}],
            )
        except anthropic.AuthenticationError:
            raise VlmError('API 인증 실패 (ANTHROPIC_API_KEY 또는 ant auth login 확인)')
        except anthropic.PermissionDeniedError:
            raise VlmError('API 권한 없음')
        except anthropic.NotFoundError:
            raise VlmError(f'모델 없음: {self.p("model")}')
        except anthropic.RateLimitError:
            raise VlmError('API 사용량 제한 (잠시 뒤 다시)')
        except anthropic.APIStatusError as e:
            raise VlmError(f'API 오류 {e.status_code}: {e.message}')
        except anthropic.APITimeoutError:
            raise VlmError(f'API 응답 시간 초과 ({self.p("timeout"):.0f}초)')
        except anthropic.APIConnectionError:
            raise VlmError('네트워크 연결 실패')
        except anthropic.AnthropicError as e:
            raise VlmError(f'API 사용 불가: {e}')
        except TypeError as e:
            # 인증 정보를 아예 못 찾으면 SDK가 요청을 만들 때 TypeError("Could not resolve authentication method")를 냄
            if 'authentication' in str(e):
                raise VlmError('API 인증 정보 없음 (ANTHROPIC_API_KEY 환경변수 또는 ant auth login 필요)')
            raise VlmError(f'요청 오류: {e}')
        if msg.stop_reason == 'refusal':
            raise VlmError('모델이 답을 거절함')
        answer = ''.join(b.text for b in msg.content if b.type == 'text').strip()
        if not answer:
            raise VlmError(f'빈 답 (stop_reason={msg.stop_reason})')
        return answer


class VlmError(Exception):
    pass


def main():
    rclpy.init()
    node = VlmCameraNode()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
