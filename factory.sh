#!/usr/bin/env bash
# 공장 시뮬레이션을 명령 하나로 켜고 끈다. (설치·빌드는 README 8절)
#
#   ./factory.sh start             전체: 분류 로봇팔 + 지게차 + 걷는 사람 3명 + 관제 GUI + 업무 화면
#   ./factory.sh start --no-person 걷는 사람 없이 (가벼움)
#   ./factory.sh start --forklift  지게차만 (가벼움)
#       --window  Gazebo 3D 창도 보기 (느림)      --no-gui  화면 없이
#   ./factory.sh gui               관제 GUI만 (이미 켜진 시뮬레이션에 연결), gui all이면 업무 화면도
#   ./factory.sh web               웹 관제 화면 → 브라우저로 http://localhost:8080 (stop 하면 같이 꺼짐)
#   ./factory.sh sort 4            상자 4개 분류 시작        ./factory.sh fetch BLUE   파랑 팔레트 반출
#   ./factory.sh status            켜져 있는지 확인          ./factory.sh stop         전부 끄기
#
# 다른 터미널에서 ros2 명령을 쓸 때는 ROS_DOMAIN_ID·GZ_PARTITION이 이 스크립트를 실행한 셸과 같아야 한다.
WS="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
LOG="$HOME/.cache/factory_amr_nav"; mkdir -p "$LOG"
[ -f "$WS/install/setup.bash" ] || { echo "먼저 빌드하세요: colcon build --symlink-install"; exit 1; }
source /opt/ros/jazzy/setup.bash; source "$WS/install/setup.bash"
[ -f "$WS/.venv/bin/activate" ] && source "$WS/.venv/bin/activate"
# WSL에서 강제로 끝난 프로그램이 공유 메모리 잠금을 남기면 ROS 통신이 통째로 멈춘다 (2026-12-10) → UDP만 씀
grep -qi microsoft /proc/version && export FASTDDS_BUILTIN_TRANSPORTS="${FASTDDS_BUILTIN_TRANSPORTS:-UDPv4}"
r2() { timeout -s KILL "$@" 2>/dev/null; }      # ros2 명령이 멈춰도 기다리지 않게

procs() {   # 이 프로젝트의 시뮬레이션 launch와 이 스크립트가 띄운 GUI: "그룹번호 이름"
  PYTHONPATH="$WS/src/control_gui:$PYTHONPATH" python3 - "$LOG/gui.pgid" <<'PY'
import os, sys
from control_gui.sim_process import find_external
for _, pgid, what in find_external():
    print(pgid, what)
try:
    for g in open(sys.argv[1]).read().split():
        try:
            cmd = open(f'/proc/{g}/cmdline', 'rb').read()
        except OSError:
            continue
        for key, name in ((b'control_gui', '관제 GUI'), (b'sorting_work_gui', '업무 화면'), (b'factory_web', '웹 관제')):
            if key == b'factory_web' and os.environ.get('FACTORY_KEEP_WEB'):   # 웹 화면의 [시뮬 다시 시작]은 자기를 끄지 않음
                continue
            if key in cmd:
                print(g, name)
                break
except OSError:
    pass
PY
}

stop_all() {
  local list; list="$(procs | sort -u)"
  [ -z "$list" ] && { echo "켜져 있는 것이 없습니다"; return; }
  while read -r pgid what; do
    echo "끄는 중: $what"; kill -INT -- "-$pgid" 2>/dev/null
  done <<< "$list"
  for sig in TERM KILL; do
    for _ in $(seq 15); do
      local alive=""; while read -r pgid _; do kill -0 -- "-$pgid" 2>/dev/null && alive="$alive $pgid"; done <<< "$list"
      [ -z "$alive" ] && break 2; sleep 1
    done
    for pgid in $alive; do kill "-$sig" -- "-$pgid" 2>/dev/null; done
  done
  sleep 1; fastdds shm clean >/dev/null 2>&1
  r2 10 ros2 daemon stop >/dev/null   # 꺼진 노드·서비스 목록이 남아 있으면 다음 start가 "준비 끝"을 너무 일찍 말함
  [ -n "$FACTORY_KEEP_WEB" ] || rm -f "$LOG/gui.pgid"      # 웹이 남아 있으면 다음 stop이 찾을 수 있게 목록도 남김
  echo "모두 껐습니다"
}

start_gui() {   # 관제 GUI, 'all'이면 업무 화면(분류)도
  open_gui 관제 control_gui control_gui
  [ "$1" = all ] && open_gui 업무 sorting_vision sorting_work_gui.py
}
open_gui() {
  setsid python3 "$(ros2 pkg prefix "$2")/lib/$2/$3" > "$LOG/gui_$2.log" 2>&1 < /dev/null &
  local pid=$!; sleep 4
  if kill -0 $pid 2>/dev/null; then echo $pid >> "$LOG/gui.pgid"; echo "$1 화면을 켰습니다"
  else echo "$1 화면을 못 켰습니다:"; tail -3 "$LOG/gui_$2.log"; fi
}

start() {
  local person=true headless=true gui=1 all=1
  for a in "$@"; do case "$a" in
    --person) person=true;; --no-person) person=false;; --forklift) all=0;; --window) headless=false;; --no-gui) gui=0;;
    *) echo "모르는 옵션: $a"; exit 1;; esac; done
  [ -n "$(procs)" ] && { echo "이미 켜져 있습니다. 먼저 ./factory.sh stop"; procs; exit 1; }
  fastdds shm clean >/dev/null 2>&1
  local cmd ready
  if [ $all = 1 ]; then
    cmd="ros2 launch sorting_vision integrated_factory.launch.py moving_mode:=moving headless:=$headless with_person:=$person"
    ready=/sort_manager/start
  else
    [ $headless = true ] && headless=True || headless=False
    cmd="ros2 launch forklift_navigation sim_nav.launch.py headless:=$headless with_person:=$person"; ready=""
  fi
  echo "켜는 중 (1~2분): $cmd"; echo "기록: $LOG/sim.log"
  setsid $cmd > "$LOG/sim.log" 2>&1 < /dev/null &
  local t0=$SECONDS ok=0
  while [ $((SECONDS - t0)) -lt 240 ]; do
    sleep 3
    [ -z "$(procs)" ] && { echo "시뮬레이션이 꺼졌습니다:"; tail -5 "$LOG/sim.log"; exit 1; }
    r2 5 ros2 lifecycle get /bt_navigator | grep -q '^active' || continue
    [ -n "$ready" ] && { r2 5 ros2 service list | grep -q "$ready" || continue; }
    ok=1; break
  done
  [ $ok = 1 ] && echo "준비 끝 ($((SECONDS - t0))초)" || echo "4분이 지나도 준비가 안 됐습니다. $LOG/sim.log 를 확인하세요"
  [ $gui = 1 ] && start_gui $([ $all = 1 ] && echo all)
  [ $ok = 1 ]
}

case "$1" in
  start) shift; start "$@";;
  stop) stop_all;;
  gui) shift; start_gui "$@";;
  web) open_gui 웹 factory_web factory_web && echo "브라우저로 http://localhost:8080";;
  status) l="$(procs)"; if [ -z "$l" ]; then echo "꺼져 있음"; else echo "$l" | cut -d' ' -f2-; echo "Nav2: $(r2 5 ros2 lifecycle get /bt_navigator || echo '응답 없음')"; fi;;
  sort) r2 20 ros2 service call /sort_manager/start factory_interfaces/srv/StartSorting "$(printf '{target_count: %d}' "${2:-4}")" || echo "응답 없음";;
  fetch) r2 20 ros2 service call "/sort_manager/fetch_$(echo "${2:-BLUE}" | tr A-Z a-z)" std_srvs/srv/Trigger || echo "응답 없음";;
  *) sed -n '2,12p' "$0" | sed 's/^# \{0,1\}//';;
esac
