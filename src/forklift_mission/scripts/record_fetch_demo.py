"""반출 미션 시연 영상 만들기: Gazebo에 카메라 2대를 잠깐 넣고, FetchZone을 보내는 동안 찍어서 MP4로 저장한다.

  왼쪽  : 방 전체를 위에서 (경로가 보임)
  오른쪽: 해당 색 팔레트 구역 가까이 (포크 넣기·들기가 보임)
  위쪽 글자: 지금 단계, 걸린 시간. 4배속으로 저장 (카메라 4 Hz → 영상 16 fps)

사용 (시뮬레이션이 떠 있고, 그 색 구역에 팔레트가 있을 때. 가상환경 + ROS source 후)
  python3 src/forklift_mission/scripts/record_fetch_demo.py RED
  → docs/videos/fetch_red.mp4  (영상은 저장소에 올리지 않음, .gitignore)
"""
import math
import os
import subprocess
import sys
import tempfile
import threading
import time

import cv2
import numpy as np
import rclpy
from factory_interfaces.action import FetchZone
from gz.msgs10.image_pb2 import Image
from gz.transport13 import Node as GzNode
from rclpy.action import ActionClient

COLOR = (sys.argv[1] if len(sys.argv) > 1 else 'RED').upper()
WS = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
OUT = os.path.join(WS, 'docs', 'videos', f'fetch_{COLOR.lower()}.mp4')
CAM_HZ, SPEEDUP = 4, 4
KR = {'RED': '빨강', 'BLUE': '파랑', 'YELLOW': '노랑', 'GREEN': '초록'}
STAGE_KR = {'TO_ZONE': '구역으로 이동', 'ALIGN': '정렬·포크 넣기', 'LIFT': '들기', 'LEAVE_ZONE': '구역 벗어남·빈 팔레트 스폰',
            'TO_OUTBOUND': '출고장으로 이동', 'DROP': '내려놓기', 'RETURN': '대기점으로 복귀'}
# 구역 가까이 카메라 (카메라 위치, 바라볼 곳)
CLOSE = {'RED': ((-2.4, -1.7, 1.9), (-1.2, 0.2, 0.2)), 'GREEN': ((-2.4, 1.3, 1.9), (-1.2, -0.3, 0.2)),
         'BLUE': ((-1.6, 2.9, 2.0), (0.0, 1.4, 0.2)), 'YELLOW': ((-1.6, -2.9, 2.0), (0.0, -1.4, 0.2))}


def cam_sdf(name, topic, w, h, fov):
    return (f'<?xml version="1.0"?><sdf version="1.9"><model name="{name}"><static>true</static><link name="l">'
            f'<sensor name="c" type="camera"><topic>{topic}</topic><update_rate>{CAM_HZ}</update_rate>'
            f'<camera><horizontal_fov>{fov}</horizontal_fov><image><width>{w}</width><height>{h}</height>'
            f'<format>R8G8B8</format></image><clip><near>0.1</near><far>40</far></clip></camera></sensor>'
            f'</link></model></sdf>')


def spawn(name, sdf, x, y, z, pitch, yaw):
    f = tempfile.NamedTemporaryFile('w', suffix='.sdf', delete=False)
    f.write(sdf)
    f.close()
    subprocess.run(['ros2', 'run', 'ros_gz_sim', 'create', '-world', 'factory', '-file', f.name, '-name', name,
                    '-x', str(x), '-y', str(y), '-z', str(z), '-P', str(pitch), '-Y', str(yaw)],
                   capture_output=True, check=True)
    os.remove(f.name)


def remove(name):
    subprocess.run(['gz', 'service', '-s', '/world/factory/remove', '--reqtype', 'gz.msgs.Entity',
                    '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', f'name: "{name}" type: MODEL'],
                   capture_output=True)


def korean_font():
    for path in ('/usr/share/fonts/truetype/nanum/NanumGothicBold.ttf', '/usr/share/fonts/truetype/nanum/NanumGothic.ttf'):
        if os.path.exists(path):
            return path
    return None


def main():
    from PIL import Image as PILImage, ImageDraw, ImageFont
    font_path = korean_font()
    font = ImageFont.truetype(font_path, 26) if font_path else ImageFont.load_default()
    small = ImageFont.truetype(font_path, 18) if font_path else ImageFont.load_default()

    # 카메라 2대 넣기
    spawn('demo_top', cam_sdf('demo_top', '/demo_top', 880, 760, 0.9), -2, 0, 21, 1.5708, 0)
    (cx, cy, cz), (tx, ty, tz) = CLOSE[COLOR]
    yaw = math.atan2(ty - cy, tx - cx)
    pitch = math.atan2(cz - tz, math.hypot(tx - cx, ty - cy))
    spawn('demo_close', cam_sdf('demo_close', '/demo_close', 760, 760, 1.0), cx, cy, cz, pitch, yaw)

    latest = {}
    gz = GzNode()
    gz.subscribe(Image, '/demo_top', lambda m: latest.__setitem__('top', m))
    gz.subscribe(Image, '/demo_close', lambda m: latest.__setitem__('close', m))
    t0 = time.time()
    while ('top' not in latest or 'close' not in latest) and time.time() - t0 < 30:
        time.sleep(0.1)

    rclpy.init()
    node = rclpy.create_node('record_fetch_demo')
    cli = ActionClient(node, FetchZone, '/forklift/fetch_zone')
    if not cli.wait_for_server(timeout_sec=20):
        print('반출 미션 서버가 없음')
        return 1
    state = {'stage': '준비', 'done': False, 'result': None}

    def on_fb(m):
        state['stage'] = m.feedback.stage

    send = cli.send_goal_async(FetchZone.Goal(color=COLOR), feedback_callback=on_fb)
    rclpy.spin_until_future_complete(node, send)
    handle = send.result()
    res_f = handle.get_result_async()
    res_f.add_done_callback(lambda f: state.update(done=True, result=f.result().result))
    spin = threading.Thread(target=lambda: rclpy.spin(node), daemon=True)
    spin.start()

    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    writer = None              # 크기는 첫 장을 보고 정함 (위에서 본 사진은 돌리면 가로가 바뀜)
    start = time.time()
    frames = 0
    tail = None
    while True:
        tick = time.time()
        top, close = latest['top'], latest['close']
        a = np.frombuffer(top.data, np.uint8).reshape(top.height, top.width, 3)
        a = np.ascontiguousarray(np.rot90(a, k=-1))                 # 위 = +y, 오른쪽 = +x
        a = cv2.resize(a, (int(a.shape[1] * 760 / a.shape[0]), 760))
        b = np.frombuffer(close.data, np.uint8).reshape(close.height, close.width, 3)
        canvas = np.full((760 + 60, a.shape[1] + b.shape[1], 3), 30, np.uint8)   # 위 글자 띠 60 px
        canvas[60:, :a.shape[1]] = a
        canvas[60:, a.shape[1]:] = b
        img = PILImage.fromarray(canvas)
        d = ImageDraw.Draw(img)
        el = time.time() - start
        d.text((14, 14), f'{KR[COLOR]} 팔레트 반출 — {STAGE_KR.get(state["stage"], state["stage"])}', font=font, fill=(255, 210, 80))
        d.text((img.width - 300, 20), f'{el:5.0f}초 경과  (영상 {SPEEDUP}배속)', font=small, fill=(220, 220, 220))
        if state['done']:
            r = state['result']
            d.text((img.width // 2 - 60, 14), '완료' if r and r.success else f'중단: {r.error if r else ""}',
                   font=font, fill=(120, 230, 120) if r and r.success else (240, 90, 90))
        frame = cv2.cvtColor(np.array(img), cv2.COLOR_RGB2BGR)
        if writer is None:
            writer = cv2.VideoWriter(OUT, cv2.VideoWriter_fourcc(*'mp4v'), CAM_HZ * SPEEDUP,
                                     (frame.shape[1], frame.shape[0]))
        writer.write(frame)
        frames += 1
        if state['done']:
            tail = tail or time.time()
            if time.time() - tail > 3.0:            # 끝난 뒤 3초 더 찍고 마침
                break
        if time.time() - start > 900:
            break
        time.sleep(max(0.0, 1.0 / CAM_HZ - (time.time() - tick)))
    writer.release()
    remove('demo_top')
    remove('demo_close')
    r = state['result']
    print(f"저장: {OUT}  ({frames}장, 실제 {time.time() - start:.0f}초 → 영상 {frames / (CAM_HZ * SPEEDUP):.0f}초)"
          f"  결과: {'성공' if r and r.success else '실패 ' + (r.error if r else '')}")
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
