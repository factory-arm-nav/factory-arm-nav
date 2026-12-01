"""시뮬레이션(Gazebo + Nav2) 프로세스를 GUI에서 켜고 끈다.

ros2 launch를 새 세션(프로세스 그룹)으로 띄워, 끌 때 그룹 전체(gz·Nav2·브리지)를 한 번에 끈다.
로그: ~/.cache/factory_amr_nav/sim.log
"""
import os
import signal
import subprocess
import threading
import time

LOG_DIR = os.path.expanduser('~/.cache/factory_amr_nav')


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
