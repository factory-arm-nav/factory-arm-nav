"""통합 시연 영상: 분류 → 반출(분류 관리자 경유) → 다시 분류를 한 편으로 찍는다.

화면 (4배속, 카메라 4 Hz → 16 fps)
  왼쪽  : 공장 전체를 위에서 (지게차 경로·분류 셀)
  가운데: 분류 셀 가까이 (컨베이어·UR10e·팔레트 4장)
  오른쪽: 위 = 지게차 전방 카메라 자세추정(/safety/pose_image), 아래 = 재고·분류 상태·반출 단계·인터록·안전 경보
  위쪽 글자: 지금 시나리오 단계, 걸린 시간

시나리오 (분류 관리자 서비스 사용, 지게차는 /sort_manager/fetch_<색>으로 출발 → 팔 대기 자세·예약·재고 갱신 포함)
  1) /sort_manager/start {target_count: N}  → DONE까지
  2) /sort_manager/fetch_<색>              → 분류 관리자 반출 상태 DONE(또는 FAILED)까지
  3) /sort_manager/start {target_count: M}  → DONE까지 (반출 뒤 분류 재개)

사용 (integrated_factory.launch.py moving_mode:=moving 이 떠 있을 때, 같은 ROS_DOMAIN_ID·GZ_PARTITION, 가상환경 + ROS source 후)
  python3 src/forklift_mission/scripts/record_factory_demo.py --sort 4 --fetch BLUE --resort 1
  → docs/videos/factory_demo.mp4 (영상은 저장소에 올리지 않음, .gitignore). ffmpeg가 있으면 H.264로 바꿈
"""
import argparse
import json
import math
import os
import shutil
import signal
import subprocess
import tempfile
import threading
import time

import cv2
import numpy as np
import rclpy
from factory_interfaces.msg import Interlock, Inventory, SafetyAlert
from factory_interfaces.srv import StartSorting
from gz.msgs10.image_pb2 import Image
from gz.transport13 import Node as GzNode
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image as RosImage
from std_msgs.msg import String
from std_srvs.srv import Trigger

WS = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
CAM_HZ, SPEEDUP = 4, 4
KR = {'RED': '빨강', 'BLUE': '파랑', 'YELLOW': '노랑', 'GREEN': '초록'}
ORDER = ['BLUE', 'RED', 'GREEN', 'YELLOW']
RGB = {'BLUE': (90, 150, 255), 'RED': (240, 90, 90), 'GREEN': (90, 210, 110), 'YELLOW': (240, 210, 60)}
STAGE_KR = {'PARKING': '팔 대기 자세로', 'STARTING': '지게차 출발 준비', 'ACCEPTED': '지게차 출발',
            'TO_ZONE': '구역으로 이동', 'ALIGN': '정렬·포크 넣기', 'LIFT': '들기', 'LEAVE_ZONE': '구역 벗어남·빈 팔레트 스폰',
            'TO_OUTBOUND': '출고장으로 이동', 'DROP': '내려놓기', 'RETURN': '대기점으로 복귀', 'DONE': '반출 끝',
            'FAILED': '반출 실패', 'PAUSED_SAFETY': '사람 감지 — 안전 정지'}
TOP = ('demo_top', (-2.0, 0.0, 21.0), 1.5708, 0.0, (880, 760), 0.9)
CELL_CAM = ((3.2, -2.2, 2.8), (0.3, 0.2, 0.5))


def cam_sdf(name, topic, w, h, fov):
    return (f'<?xml version="1.0"?><sdf version="1.9"><model name="{name}"><static>true</static><link name="l">'
            f'<sensor name="c" type="camera"><topic>{topic}</topic><update_rate>{CAM_HZ}</update_rate>'
            f'<camera><horizontal_fov>{fov}</horizontal_fov><image><width>{w}</width><height>{h}</height>'
            f'<format>R8G8B8</format></image><clip><near>0.1</near><far>40</far></clip></camera></sensor>'
            f'</link></model></sdf>')


def spawn(name, sdf, x, y, z, pitch, yaw):
    with tempfile.NamedTemporaryFile('w', suffix='.sdf', delete=False) as f:
        f.write(sdf)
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


def to_h264(path):
    exe = shutil.which('ffmpeg')
    if exe is None:
        print('H.264 변환 건너뜀: ffmpeg 없음 (sudo apt install ffmpeg)')
        return
    tmp = path[:-4] + '_h264.mp4'
    r = subprocess.run([exe, '-y', '-loglevel', 'error', '-i', path, '-c:v', 'libx264', '-pix_fmt', 'yuv420p',
                        '-vf', 'scale=trunc(iw/2)*2:trunc(ih/2)*2', '-movflags', '+faststart', tmp],
                       capture_output=True, text=True)
    if r.returncode == 0 and os.path.exists(tmp):
        os.replace(tmp, path)
        print('H.264로 변환함')
    else:
        print('H.264 변환 실패 (mp4v 그대로 둠):', r.stderr.strip()[-300:])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--sort', type=int, default=4, help='처음 분류 개수')
    ap.add_argument('--fetch', default='BLUE', help='반출할 색')
    ap.add_argument('--resort', type=int, default=1, help='반출 뒤 다시 분류할 개수 (0이면 안 함)')
    ap.add_argument('-o', default=os.path.join(WS, 'docs', 'videos', 'factory_demo.mp4'))
    a = ap.parse_args()
    color = a.fetch.upper()

    def on_term(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, on_term)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('record_factory_demo')
    S = {'inv': None, 'fetch': {}, 'il': '', 'alerts': [], 'pose_img': None, 'stage': '준비'}
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    node.create_subscription(Inventory, '/inventory', lambda m: S.__setitem__('inv', m), 10)
    node.create_subscription(String, '/sort_manager/fetch_status',
                             lambda m: S.__setitem__('fetch', json.loads(m.data)), latched)
    node.create_subscription(Interlock, '/forklift/interlock', lambda m: S.__setitem__('il', m.reason), latched)

    def on_alert(m):
        S['alerts'].insert(0, (m.level, m.message))
        del S['alerts'][6:]
    node.create_subscription(SafetyAlert, '/safety/alert', on_alert, 10)

    def on_pose_img(m):
        if m.encoding in ('bgr8', 'rgb8'):
            x = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step // 3, 3)[:, :m.width]
            S['pose_img'] = x[:, :, ::-1].copy() if m.encoding == 'bgr8' else x.copy()
    node.create_subscription(RosImage, '/safety/pose_image', on_pose_img, 2)
    start_cli = node.create_client(StartSorting, '/sort_manager/start')
    fetch_cli = node.create_client(Trigger, f'/sort_manager/fetch_{color.lower()}')
    spin = threading.Thread(target=lambda: rclpy.spin(node), daemon=True)
    spin.start()
    if not (start_cli.wait_for_service(timeout_sec=30) and fetch_cli.wait_for_service(timeout_sec=10)):
        print('분류 관리자 서비스가 없음 (integrated_factory.launch.py가 떠 있는지 확인)')
        rclpy.try_shutdown()
        return 1

    from PIL import Image as PILImage, ImageDraw, ImageFont
    fp = korean_font()
    font = ImageFont.truetype(fp, 26) if fp else ImageFont.load_default()
    small = ImageFont.truetype(fp, 18) if fp else ImageFont.load_default()

    latest = {}
    gz = GzNode()
    gz.subscribe(Image, '/demo_top', lambda m: latest.__setitem__('top', m))
    gz.subscribe(Image, '/demo_cell', lambda m: latest.__setitem__('cell', m))
    spawned = []
    writer = None
    try:
        name, (x, y, z), pitch, yaw, (w, h), fov = TOP
        spawn(name, cam_sdf(name, '/demo_top', w, h, fov), x, y, z, pitch, yaw)
        spawned.append(name)
        (cx, cy, cz), (tx, ty, tz) = CELL_CAM
        spawn('demo_cell', cam_sdf('demo_cell', '/demo_cell', 760, 760, 1.1), cx, cy, cz,
              math.atan2(cz - tz, math.hypot(tx - cx, ty - cy)), math.atan2(ty - cy, tx - cx))
        spawned.append('demo_cell')
        t0 = time.time()
        while ('top' not in latest or 'cell' not in latest) and time.time() - t0 < 40:
            time.sleep(0.1)
        if 'top' not in latest or 'cell' not in latest:
            print('카메라 영상이 40초 안에 안 옴')
            return 1

        # 시나리오 단계: (글자, 시작 함수, 끝 조건, 시간 한도[s])
        def start(n):
            S['start_reply'] = None
            start_cli.call_async(StartSorting.Request(target_count=n)).add_done_callback(
                lambda f: S.__setitem__('start_reply', f.result()))

        def fetch():
            S['fetch'] = {}
            fetch_cli.call_async(Trigger.Request()).add_done_callback(lambda f: S.__setitem__('fetch_reply', f.result()))
        inv = lambda: S['inv']   # noqa: E731
        steps = [(f'① 분류 {a.sort}개', lambda: start(a.sort),
                  lambda: inv() and inv().sort_state == 'DONE' and inv().processed >= a.sort, 900),
                 (f'② {KR[color]} 팔레트 반출 (분류 관리자 → 지게차)', fetch,
                  lambda: S['fetch'].get('stage') in ('DONE', 'FAILED', 'CANCELED'), 900)]
        if a.resort > 0:
            steps.append((f'③ 반출 뒤 분류 재개 {a.resort}개', lambda: start(a.resort),
                          lambda: inv() and inv().sort_state == 'DONE' and inv().processed >= a.resort
                          and S.get('resort_started'), 600))
        os.makedirs(os.path.dirname(a.o), exist_ok=True)
        t_all = time.time()
        log = []
        failed = False
        for i, (title, act, done, limit) in enumerate(steps):
            if i == 2:
                S['resort_started'] = False
            act()
            ts = time.time()
            tail = None
            while True:
                tick = time.time()
                if i == 2 and not S['resort_started'] and inv() and inv().sort_state == 'RUNNING':
                    S['resort_started'] = True
                top, cell = latest['top'], latest['cell']
                A = np.frombuffer(top.data, np.uint8).reshape(top.height, top.width, 3)
                A = np.ascontiguousarray(np.rot90(A, k=-1))
                A = cv2.resize(A, (int(A.shape[1] * 760 / A.shape[0]), 760))
                B = np.frombuffer(cell.data, np.uint8).reshape(cell.height, cell.width, 3)
                canvas = np.full((820, A.shape[1] + B.shape[1] + 640, 3), 30, np.uint8)
                canvas[60:, :A.shape[1]] = A
                canvas[60:, A.shape[1]:A.shape[1] + B.shape[1]] = B
                if S['pose_img'] is not None:
                    canvas[60:420, -640:] = cv2.resize(S['pose_img'], (640, 360))
                img = PILImage.fromarray(canvas)
                d = ImageDraw.Draw(img)
                x0, y0 = img.width - 630, 430
                m = inv()
                if m is not None:
                    d.text((x0, y0), f'분류: {m.sort_state}  {m.processed}/{m.target}   출고장 빈 칸 {m.outbound_free}',
                           font=small, fill=(230, 230, 230))
                    for k, c in enumerate(ORDER):
                        d.text((x0 + k * 150, y0 + 28), f'{KR[c]} {m.counts[k]}{" 예약" if m.reserved[k] else ""}',
                               font=small, fill=RGB[c])
                st = S['fetch'].get('stage')
                d.text((x0, y0 + 62), f'반출: {STAGE_KR.get(st, st) if st else "—"}', font=small, fill=(255, 210, 80))
                d.text((x0, y0 + 90), f'인터록: {S["il"] or "막은 팔레트 없음"}', font=small, fill=(200, 200, 255))
                d.text((x0, y0 + 124), '안전 경보 (/safety/alert)', font=small, fill=(220, 220, 220))
                for k, (lv, text) in enumerate(S['alerts'][:5]):
                    d.text((x0, y0 + 152 + k * 25), text[:34], font=small,
                           fill=[(150, 220, 150), (255, 200, 80), (255, 110, 110)][min(lv, 2)])
                d.text((14, 14), title, font=font, fill=(255, 210, 80))
                d.text((img.width - 420, 20), f'이번 {time.time() - ts:4.0f}초 · 전체 {time.time() - t_all:4.0f}초 ({SPEEDUP}배속)',
                       font=small, fill=(220, 220, 220))
                frame = cv2.cvtColor(np.array(img), cv2.COLOR_RGB2BGR)
                if writer is None:
                    writer = cv2.VideoWriter(a.o, cv2.VideoWriter_fourcc(*'mp4v'), CAM_HZ * SPEEDUP,
                                             (frame.shape[1], frame.shape[0]))
                writer.write(frame)
                ok = False
                try:
                    ok = bool(done())
                except Exception:
                    ok = False
                if ok:
                    tail = tail or time.time()
                    if time.time() - tail > 3.0:
                        break
                if i != 1 and inv() and inv().sort_state == 'PAUSED' and not any(inv().reserved) and time.time() - ts > 5:
                    print(f'{title}: 분류가 오류로 멈춤(PAUSED) → 녹화 끝')
                    failed = True
                    break
                if time.time() - ts > limit:
                    print(f'{title}: 시간 초과 {limit}초')
                    failed = True
                    break
                time.sleep(max(0.0, 1.0 / CAM_HZ - (time.time() - tick)))
            m = inv()
            log.append((title, round(time.time() - ts), list(m.counts) if m else None, S['fetch'].get('stage')))
            print(f'{title}: {log[-1][1]}초  재고 {log[-1][2]}  반출 {log[-1][3]}', flush=True)
            if failed or (i == 1 and S['fetch'].get('stage') != 'DONE'):
                return 1
        return 0
    except KeyboardInterrupt:
        print('중단됨 → 정리', flush=True)
        return 130
    finally:
        if writer is not None:
            writer.release()
            print(f'저장: {a.o}', flush=True)
            to_h264(a.o)
        for n in spawned:
            remove(n)
        rclpy.try_shutdown()
        spin.join(2.0)


if __name__ == '__main__':
    raise SystemExit(main())
