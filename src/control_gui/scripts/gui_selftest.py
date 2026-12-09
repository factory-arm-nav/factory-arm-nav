"""관제 GUI 자동 점검: 사람이 누르듯 버튼을 눌러 보고, 화면 응답 지연을 잰다.

사용 (다른 시뮬레이션·관제 GUI가 떠 있지 않을 때, 빌드·source·가상환경 후)
  QT_QPA_PLATFORM=offscreen python3 src/control_gui/scripts/gui_selftest.py
  (창을 보면서 하려면 QT_QPA_PLATFORM=offscreen 없이)

순서: 시뮬레이션 [시작] → [빨강] 주행 → [출고장 O1] 주행 중 [멈춤] → [다시 시작] → [초록] 주행 → [종료]
점검: 시작·다시 시작 직후 목적지 버튼이 꺼져 있는지, 다시 시작 직후 이전 위치가 지워졌는지
화면 응답 지연: 50 ms마다 도는 타이머가 실제로 몇 ms 늦게 도는지(= 그동안 버튼 입력도 기다림)
"""
import math
import re
import sys
import time

from PySide6.QtCore import QElapsedTimer, QTimer
from PySide6.QtWidgets import QApplication

from control_gui.main import ControlWindow
from factory_gui_common.ros_qt_bridge import RosQtBridge

app = QApplication(sys.argv)
bridge = RosQtBridge('gui_check')
win = ControlWindow(bridge, 'plan')
bridge.start()
win.cmd.start()
win.agent.start()
app.aboutToQuit.connect(win.shutdown)
app.aboutToQuit.connect(bridge.shutdown)
win.show()

# ---- 화면 응답 지연 측정 ----
cur = {'name': '준비', 'lags': []}
report = []
clock = QElapsedTimer()
clock.start()


def tick():
    cur['lags'].append(max(0, clock.restart() - 50))


mon = QTimer()
mon.timeout.connect(tick)
mon.start(50)


def pos():
    m = re.match(r'\(([-+\d.]+), ([-+\d.]+)\)', win.lbl_pos.text())
    return (float(m.group(1)), float(m.group(2))) if m else None


def near_standby():
    p = pos()
    return p is not None and math.hypot(p[0] + 8.0, p[1] + 4.0) < 0.5


# ---- 단계: (이름, 할 일, 끝났는지 확인, 제한 시간) ----
def click(b):
    return lambda: b.click()


def nav_ready():
    return '준비됨' in win.lbl_nav.text()


checks = {}


def start_and_check():
    win.btn_sim_start.click()
    checks['시작 직후 목적지 버튼'] = '꺼짐(정상)' if not win.dest_buttons['빨강 팔레트 앞'].isEnabled() else '켜짐(문제)'


def restart_and_check():
    win.btn_sim_restart.click()
    checks['다시 시작 직후 목적지 버튼'] = '꺼짐(정상)' if not win.dest_buttons['초록 팔레트 앞'].isEnabled() else '켜짐(문제)'
    checks['다시 시작 직후 위치 표시'] = win.lbl_pos.text()


def arrived():
    t = win.lbl_result.text()
    return any(k in t for k in ('도착', '실패', '거절', '응답 없음'))


steps = [
    ('시뮬레이션 [시작]', start_and_check, lambda: win.sim.running and nav_ready() and near_standby(), 120),
    ('[빨강] 팔레트 앞 주행', click(win.dest_buttons['빨강 팔레트 앞']), arrived, 150),
    ('[출고장 O1] 출발, 6초 뒤 [멈춤]', click(win.dest_buttons['출고장 O1 앞']), None, 6),
    ('  → [멈춤]', click(win.btn_nav_stop), lambda: '취소됨' in win.lbl_result.text(), 15),
    ('[다시 시작]', restart_and_check,
     lambda: win.sim.running and not win.sim.stopping and nav_ready() and near_standby(), 150),
    ('다시 시작 후 [초록] 팔레트 앞 주행', click(win.dest_buttons['초록 팔레트 앞']), arrived, 150),
    ('시뮬레이션 [종료]', click(win.btn_sim_stop), lambda: not win.sim.running and not win.sim.stopping, 60),
]
state = {'i': -1, 't0': 0.0}


def finish_phase(ok, note=''):
    lags = cur['lags'] or [0]
    report.append((cur['name'], ok, time.time() - state['t0'], max(lags), sum(lags) / len(lags), note))


def drive():
    i = state['i']
    if i >= 0:
        name, _, done, limit = steps[i]
        elapsed = time.time() - state['t0']
        if done is None:
            if elapsed < limit:
                return
            finish_phase(True)
        elif done():
            finish_phase(True, f"결과칸='{win.lbl_result.text()}' 위치={win.lbl_pos.text()} 위치추정={win.lbl_loc.text()}")
        elif elapsed > limit:
            finish_phase(False, f"제한 {limit}s 초과: 결과칸='{win.lbl_result.text()}' 시뮬상태='{win.lbl_sim.text()}' "
                                f"위치={win.lbl_pos.text()} 위치추정={win.lbl_loc.text()}")
        else:
            return
    state['i'] += 1
    if state['i'] >= len(steps):
        runner.stop()
        print('\n===== 관제 GUI 자동 점검 결과 =====')
        for name, ok, dt, mx, avg, note in report:
            print(f"{'✅' if ok else '❌'} {name:<26} {dt:6.1f}초  화면지연 최대 {mx:4d} ms / 평균 {avg:5.1f} ms  {note}")
        for k, v in checks.items():
            print(f'   점검: {k} = {v}')
        QTimer.singleShot(500, app.quit)
        return
    name, action, _, _ = steps[state['i']]
    cur['name'], cur['lags'] = name, []
    state['t0'] = time.time()
    print(f'▶ {name}', flush=True)
    action()


runner = QTimer()
runner.timeout.connect(drive)
QTimer.singleShot(3000, lambda: runner.start(200))
sys.exit(app.exec())
