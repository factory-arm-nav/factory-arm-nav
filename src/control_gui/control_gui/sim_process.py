"""시뮬레이션(Gazebo + Nav2) 프로세스를 GUI에서 켜고 끈다.

ros2 launch를 새 세션(프로세스 그룹)으로 띄워, 끌 때 그룹 전체(gz·Nav2·브리지)를 한 번에 끈다.
로그: ~/.cache/factory_amr_nav/sim.log

터미널 등 다른 곳에서 띄운 시뮬레이션(우리 패키지의 ros2 launch)도 찾아서 끌 수 있다 (find_external, stop_external).
"""
import os
import signal
import subprocess
import sys
import threading
import time

LOG_DIR = os.path.expanduser('~/.cache/factory_amr_nav')

# 이 프로젝트의 시뮬레이션 launch로 볼 패키지 (다른 프로젝트의 ros2 launch는 건드리지 않음)
OUR_LAUNCH_PKGS = ('factory_bringup', 'forklift_navigation', 'sorting_vision')


def find_external(exclude_pgids=()):
    """우리 패키지의 `ros2 launch` 프로세스 목록 [(pid, pgid, 'pkg file'), ...].

    /proc/<pid>/cmdline으로 실제 인자를 읽는다 (ps는 긴 경로가 잘리고, pgrep -f는 자기 명령에도 걸림).
    """
    found = []
    for name in os.listdir('/proc'):
        if not name.isdigit():
            continue
        try:
            with open(f'/proc/{name}/cmdline', 'rb') as f:
                args = [a.decode(errors='replace') for a in f.read().split(b'\0') if a]
            pgid = os.getpgid(int(name))
        except (OSError, ProcessLookupError):
            continue
        # python3 /opt/ros/jazzy/bin/ros2 launch <pkg> <file> ...
        idx = next((i for i, a in enumerate(args) if os.path.basename(a) == 'ros2'), None)
        if idx is None or args[idx + 1:idx + 2] != ['launch'] or len(args) < idx + 4:
            continue
        pkg, launch_file = args[idx + 2], args[idx + 3]
        if pkg in OUR_LAUNCH_PKGS and pgid not in exclude_pgids:
            found.append((int(name), pgid, f'{pkg} {launch_file}'))
    return found


def stop_external(pgid, timeout: float = 10.0):
    """다른 곳에서 띄운 시뮬레이션의 프로세스 그룹을 끈다: Ctrl+C → SIGTERM → SIGKILL.

    관제 GUI가 그 launch 안에서 실행 중이면 GUI도 같이 꺼지므로, 끄는 일은 새 세션의 도우미 프로세스(Python)가 끝까지 맡는다.
    """
    return subprocess.Popen([sys.executable, '-c', _STOP_HELPER, str(int(pgid)), str(timeout)],
                            stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                            start_new_session=True)


# 도우미: GUI와 다른 세션에서 실행 (sh의 kill은 dash에서 '--'를 못 받아 Python으로 씀)
_STOP_HELPER = """
import os, signal, sys, time
pgid, timeout = int(sys.argv[1]), float(sys.argv[2])
def alive():
    try:
        os.killpg(pgid, 0)
        return True
    except ProcessLookupError:
        return False
for sig, wait in ((signal.SIGINT, timeout), (signal.SIGTERM, 4.0), (signal.SIGKILL, 2.0)):
    try:
        os.killpg(pgid, sig)
    except ProcessLookupError:
        break
    t0 = time.time()
    while alive() and time.time() - t0 < wait:
        time.sleep(0.2)
    if not alive():
        break
"""


class SimProcess:
    def __init__(self):
        self._proc = None
        self.with_person = False
        self.gazebo_window = False
        self.stopping = False

    @property
    def running(self) -> bool:
        return self._proc is not None and self._proc.poll() is None

    def stop_async(self, done=None):
        """화면이 멈추지 않게 별도 스레드에서 끈다(10초 넘게 걸릴 수 있음). 끝나면 done() 호출."""
        if self.stopping:
            return
        self.stopping = True

        def run():
            try:
                self.stop()
            finally:
                self.stopping = False
                if done:
                    done()
        threading.Thread(target=run, daemon=True).start()

    def start(self, with_person: bool, gazebo_window: bool):
        if self.running:
            return
        os.makedirs(LOG_DIR, exist_ok=True)
        self.with_person, self.gazebo_window = with_person, gazebo_window
        cmd = ['ros2', 'launch', 'forklift_navigation', 'sim_nav.launch.py',
               f"with_person:={'true' if with_person else 'false'}",
               f"headless:={'False' if gazebo_window else 'True'}"]
        self._log = open(os.path.join(LOG_DIR, 'sim.log'), 'w')
        self._proc = subprocess.Popen(cmd, stdout=self._log, stderr=subprocess.STDOUT,
                                      stdin=subprocess.DEVNULL, start_new_session=True)

    def stop(self, timeout: float = 10.0):
        """Ctrl+C(SIGINT) → 안 꺼지면 SIGTERM → 그래도 남으면 SIGKILL."""
        if self._proc is None:
            return
        pgid = self._proc.pid
        for sig, wait in ((signal.SIGINT, timeout), (signal.SIGTERM, 4.0), (signal.SIGKILL, 2.0)):
            try:
                os.killpg(pgid, sig)
            except ProcessLookupError:
                break
            t0 = time.time()
            while time.time() - t0 < wait:
                if self._proc.poll() is not None and not self._group_alive(pgid):
                    break
                time.sleep(0.2)
            else:
                continue
            break
        self._proc = None
        self._log.close()

    @staticmethod
    def _group_alive(pgid) -> bool:
        try:
            os.killpg(pgid, 0)
            return True
        except ProcessLookupError:
            return False
