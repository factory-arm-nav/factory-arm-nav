"""반출 미션 시연 영상 만들기: Gazebo에 카메라 2대를 잠깐 넣고, FetchZone을 보내는 동안 찍어서 MP4로 저장한다.

  왼쪽  : 방 전체를 위에서 (경로가 보임)
  가운데: 해당 색 팔레트 구역 가까이 (포크 넣기·들기가 보임)
  오른쪽: 안전 모니터가 켜져 있으면 지게차 전방 카메라 자세추정 그림(/safety/pose_image)과 최근 경보 (D-119)
  위쪽 글자: 지금 단계, 걸린 시간. 4배속으로 저장 (카메라 4 Hz → 영상 16 fps)

사용 (시뮬레이션이 떠 있고, 그 색 구역에 팔레트가 있을 때. 가상환경 + ROS source 후)
  python3 src/forklift_mission/scripts/record_fetch_demo.py RED
  → docs/videos/fetch_red.mp4  (영상은 저장소에 올리지 않음, .gitignore)
  python3 src/forklift_mission/scripts/record_fetch_demo.py RED BLUE YELLOW GREEN
  → 4색을 차례로 반출하며 한 편으로 이어 찍음: docs/videos/fetch_all.mp4
    (가까이 카메라는 색마다 그 구역으로 바꿔 넣음)

끝낼 때 (D-121 점검 후 수정)
  - 반출 서버가 없으면 카메라를 넣기 전에 끝냄 (예전엔 위쪽 카메라가 world에 남았음)
  - Ctrl+C·오류·kill(SIGTERM)이어도 영상을 닫고(MP4가 깨지지 않게), 진행 중 반출을 취소하고, 넣은 카메라를 지움
  - 저장 뒤 H.264로 바꿈: OpenCV 기본 mp4v는 PowerPoint·브라우저에서 안 열릴 수 있음.
    ffmpeg가 필요함 (sudo apt install ffmpeg, 또는 가상환경에 pip install imageio-ffmpeg). 없으면 mp4v 그대로 둠
"""
import math
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time

import cv2
import numpy as np
import rclpy
from factory_interfaces.action import FetchZone
from factory_interfaces.msg import SafetyAlert
from sensor_msgs.msg import Image as RosImage
from gz.msgs10.image_pb2 import Image
from gz.transport13 import Node as GzNode
from rclpy.action import ActionClient
from rclpy.signals import SignalHandlerOptions

COLORS = [c.upper() for c in sys.argv[1:]] or ['RED']
WS = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
OUT = os.path.join(WS, 'docs', 'videos', f'fetch_{COLORS[0].lower() if len(COLORS) == 1 else "all"}.mp4')
CAM_HZ, SPEEDUP = 4, 4
KR = {'RED': '빨강', 'BLUE': '파랑', 'YELLOW': '노랑', 'GREEN': '초록'}
STAGE_KR = {'TO_ZONE': '구역으로 이동', 'ALIGN': '정렬·포크 넣기', 'LIFT': '들기', 'LEAVE_ZONE': '구역 벗어남·빈 팔레트 스폰',
            'TO_OUTBOUND': '출고장으로 이동', 'DROP': '내려놓기', 'RETURN': '대기점으로 복귀',
            'PAUSED_SAFETY': '사람 감지 — 안전 정지'}
# 구역 가까이 카메라 (카메라 위치, 바라볼 곳)
CLOSE = {'RED': ((-2.4, -1.7, 1.9), (-1.2, 0.2, 0.2)), 'GREEN': ((-2.4, 1.3, 1.9), (-1.2, -0.3, 0.2)),
         'BLUE': ((-1.8, 3.3, 2.2), (0.0, 1.6, 0.2)), 'YELLOW': ((-1.8, -3.3, 2.2), (0.0, -1.6, 0.2))}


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


def find_ffmpeg():
    exe = shutil.which('ffmpeg')
    if exe:
        return exe
    try:
        import imageio_ffmpeg
        return imageio_ffmpeg.get_ffmpeg_exe()
    except Exception:
        return None


def to_h264(path):
    """mp4v → H.264(yuv420p). 성공하면 같은 이름으로 바꿔 놓음. ffmpeg가 없거나 실패하면 원본 유지."""
    exe = find_ffmpeg()
    if exe is None:
        print('H.264 변환 건너뜀: ffmpeg 없음 (sudo apt install ffmpeg). 지금 파일은 mp4v라 PowerPoint에서 안 열릴 수 있음')
        return False
    tmp = path[:-4] + '_h264.mp4'
    r = subprocess.run([exe, '-y', '-loglevel', 'error', '-i', path, '-c:v', 'libx264', '-pix_fmt', 'yuv420p',
                        '-vf', 'scale=trunc(iw/2)*2:trunc(ih/2)*2', '-movflags', '+faststart', tmp],
                       capture_output=True, text=True)
    if r.returncode != 0 or not os.path.exists(tmp):
        print('H.264 변환 실패 (mp4v 그대로 둠):', r.stderr.strip()[-300:])
        return False
    os.replace(tmp, path)
    print('H.264로 변환함')
    return True


def spawn_close(color):
    (cx, cy, cz), (tx, ty, tz) = CLOSE[color]
    yaw = math.atan2(ty - cy, tx - cx)
    pitch = math.atan2(cz - tz, math.hypot(tx - cx, ty - cy))
    spawn('demo_close', cam_sdf('demo_close', '/demo_close', 760, 760, 1.0), cx, cy, cz, pitch, yaw)


def spin_until_shutdown(node):
    try:
        rclpy.spin(node)
    except Exception:          # 끝낼 때 rclpy.try_shutdown()이 spin을 깨움
        pass


def main():
    # kill(SIGTERM)도 Ctrl+C처럼 처리 → 아래 finally에서 정리
    def on_term(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, on_term)
    # rclpy가 신호를 가로채 먼저 종료하면 Ctrl+C 뒤 반출 취소를 못 보냄 → 신호는 파이썬이 처리
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('record_fetch_demo')
    cli = ActionClient(node, FetchZone, '/forklift/fetch_zone')
    spin = threading.Thread(target=spin_until_shutdown, args=(node,), daemon=True)
    spin.start()
    # 카메라를 넣기 전에 서버부터 확인 (없으면 world에 아무것도 남기지 않고 끝냄)
    if not cli.wait_for_server(timeout_sec=20):
        print('반출 미션 서버가 없음')
        rclpy.try_shutdown()
        spin.join(2.0)
        return 1

    run = {'writer': None, 'handle': None, 'spawned': []}
    try:
        return record(node, cli, run)
    except KeyboardInterrupt:
        print('\n중단됨 (Ctrl+C) → 정리', flush=True)
        if run['handle'] is not None:
            run['handle'].cancel_goal_async()          # 지게차는 미션 서버가 그 자리에서 세움(팔레트를 들었으면 내려놓음)
            time.sleep(0.5)
        return 130
    finally:
        if run['writer'] is not None:
            run['writer'].release()                    # 이걸 안 하면 MP4 끝부분(목차)이 없어 안 열림
            print(f'저장: {OUT}', flush=True)
            to_h264(OUT)
        for name in run['spawned']:
            remove(name)
        # ROS 스레드가 끝난 뒤에 파이썬을 끝냄 (돌던 채로 끝나면 C++ 쪽이 "terminate called"로 죽음, 2026-12-07)
        rclpy.try_shutdown()
        spin.join(2.0)


def record(node, cli, run):
    from PIL import Image as PILImage, ImageDraw, ImageFont
    font_path = korean_font()
    font = ImageFont.truetype(font_path, 26) if font_path else ImageFont.load_default()
    small = ImageFont.truetype(font_path, 18) if font_path else ImageFont.load_default()

    latest = {}
    gz = GzNode()
    gz.subscribe(Image, '/demo_top', lambda m: latest.__setitem__('top', m))
    gz.subscribe(Image, '/demo_close', lambda m: latest.__setitem__('close', m))
    run['spawned'].append('demo_top')
    spawn('demo_top', cam_sdf('demo_top', '/demo_top', 880, 760, 0.9), -2, 0, 21, 1.5708, 0)
    safety = {'img': None, 'alerts': []}

    def on_pose_img(m):
        if m.encoding in ('bgr8', 'rgb8'):
            a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step // 3, 3)[:, :m.width]
            safety['img'] = a[:, :, ::-1].copy() if m.encoding == 'bgr8' else a.copy()     # → RGB

    def on_alert(m):
        safety['alerts'].insert(0, (m.level, m.message))
        del safety['alerts'][8:]
    node.create_subscription(RosImage, '/safety/pose_image', on_pose_img, 2)
    node.create_subscription(SafetyAlert, '/safety/alert', on_alert, 10)
    t0 = time.time()
    while safety['img'] is None and time.time() - t0 < 10:     # 안전 모니터가 있으면 10초 안에 그림이 옴
        time.sleep(0.2)
    safety_on = safety['img'] is not None                      # 영상 크기는 처음에 정해지므로 여기서 한 번만 정함
    print('안전 화면:', '켬' if safety_on else '없음 (안전 모니터가 꺼져 있음)', flush=True)

    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    writer = None              # 크기는 첫 장을 보고 정함 (위에서 본 사진은 돌리면 가로가 바뀜) → run['writer']에도 둠
    start = time.time()
    frames = 0
    summary = []
    for n, color in enumerate(COLORS, 1):
        latest.pop('close', None)
        run['spawned'].append('demo_close')
        spawn_close(color)
        t0 = time.time()
        while ('top' not in latest or 'close' not in latest) and time.time() - t0 < 30:
            time.sleep(0.1)
        if 'top' not in latest or 'close' not in latest:
            print('카메라 영상이 30초 안에 안 옴 (Gazebo 렌더링 확인)')
            return 1
        state = {'stage': '준비', 'done': False, 'result': None}
        send = cli.send_goal_async(FetchZone.Goal(color=color),
                                   feedback_callback=lambda m: state.__setitem__('stage', m.feedback.stage))
        while not send.done():
            time.sleep(0.05)
        handle = send.result()
        run['handle'] = handle if handle.accepted else None
        if not handle.accepted:
            state.update(done=True, result=None)
        else:
            handle.get_result_async().add_done_callback(lambda f: state.update(done=True, result=f.result().result))
        m_start = time.time()
        tail = None
        while True:
            tick = time.time()
            top, close = latest['top'], latest['close']
            a = np.frombuffer(top.data, np.uint8).reshape(top.height, top.width, 3)
            a = np.ascontiguousarray(np.rot90(a, k=-1))                 # 위 = +y, 오른쪽 = +x
            a = cv2.resize(a, (int(a.shape[1] * 760 / a.shape[0]), 760))
            b = np.frombuffer(close.data, np.uint8).reshape(close.height, close.width, 3)
            side = 640 if safety_on else 0                                          # 안전 화면 (켜져 있을 때만)
            canvas = np.full((760 + 60, a.shape[1] + b.shape[1] + side, 3), 30, np.uint8)   # 위 글자 띠 60 px
            canvas[60:, :a.shape[1]] = a
            canvas[60:, a.shape[1]:a.shape[1] + b.shape[1]] = b
            if side and safety['img'] is not None:
                c = cv2.resize(safety['img'], (640, 480))
                canvas[60:540, -640:] = c
            img = PILImage.fromarray(canvas)
            d = ImageDraw.Draw(img)
            if side:
                x0 = img.width - 640
                d.text((x0 + 10, 548), '안전 경보 (/safety/alert)', font=small, fill=(220, 220, 220))
                for k, (lv, text) in enumerate(safety['alerts'][:8]):
                    d.text((x0 + 10, 578 + k * 25), text, font=small,
                           fill=[(150, 220, 150), (255, 200, 80), (255, 110, 110)][min(lv, 2)])
            head = f'[{n}/{len(COLORS)}] ' if len(COLORS) > 1 else ''
            d.text((14, 14), f'{head}{KR[color]} 팔레트 반출 — {STAGE_KR.get(state["stage"], state["stage"])}',
                   font=font, fill=(255, 210, 80))
            d.text((img.width - 360, 20), f'이번 {time.time() - m_start:4.0f}초 · 전체 {time.time() - start:4.0f}초 ({SPEEDUP}배속)',
                   font=small, fill=(220, 220, 220))
            if state['done']:
                r = state['result']
                d.text((img.width // 2 + 40, 14), '완료' if r and r.success else f'중단: {r.error if r else "거절"}',
                       font=font, fill=(120, 230, 120) if r and r.success else (240, 90, 90))
            frame = cv2.cvtColor(np.array(img), cv2.COLOR_RGB2BGR)
            if writer is None:
                writer = run['writer'] = cv2.VideoWriter(OUT, cv2.VideoWriter_fourcc(*'mp4v'), CAM_HZ * SPEEDUP,
                                                         (frame.shape[1], frame.shape[0]))
            writer.write(frame)
            frames += 1
            if state['done']:
                tail = tail or time.time()
                if time.time() - tail > 3.0:            # 끝난 뒤 3초 더 찍고 다음으로
                    break
            if time.time() - m_start > 900:
                break
            time.sleep(max(0.0, 1.0 / CAM_HZ - (time.time() - tick)))
        run['handle'] = None
        r = state['result']
        ok = bool(r and r.success)
        summary.append((color, ok, time.time() - m_start - 3.0, '' if ok else (r.error if r else '거절')))
        print(f"  {KR[color]}: {'성공' if ok else '실패 ' + summary[-1][3]}  {summary[-1][2]:.0f}초", flush=True)
        remove('demo_close')
        run['spawned'].remove('demo_close')
        if not ok:
            break
    print(f"{frames}장, 실제 {time.time() - start:.0f}초 → 영상 {frames / (CAM_HZ * SPEEDUP):.0f}초")
    print('결과: ' + ', '.join(f"{KR[c]} {'✅' if ok else '❌'} {t:.0f}초" for c, ok, t, _ in summary))
    return 0 if all(ok for _, ok, _, _ in summary) and len(summary) == len(COLORS) else 1


if __name__ == '__main__':
    sys.exit(main())
