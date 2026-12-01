#!/usr/bin/env bash
# 지도 저장 + 원점 보정: slam:=True 실행 중에 쓴다.
#
# 매핑 중에는 로봇 시작점(대기점, zone_poses.yaml standby)이 지도 원점이라,
# 저장된 YAML의 origin에 대기점 좌표를 더해 "지도 좌표 = world 좌표"(DECISION D-112)로 맞춘다.
# 대기점의 yaw가 0이라 회전 보정은 필요 없다. yaw를 바꾸면 이 스크립트도 바꿀 것.
#
# 사용: bash src/forklift_navigation/scripts/save_map.sh [지도 이름]   (기본: warehouse)
set -euo pipefail

# 대기점 좌표를 zone_poses.yaml에서 읽음
read START_X START_Y START_YAW < <(python3 -c "
import yaml, os
from ament_index_python.packages import get_package_share_directory as g
s = yaml.safe_load(open(os.path.join(g('factory_gazebo'), 'config', 'zone_poses.yaml')))['standby']
print(s['x'], s['y'], s['yaw'])")
if [ "$(python3 -c "print(abs($START_YAW) > 1e-6)")" = "True" ]; then
  echo "대기점 yaw가 0이 아님($START_YAW): 이 스크립트는 회전 보정을 하지 않으므로 직접 고쳐야 합니다." >&2; exit 1
fi
NAME="${1:-warehouse}"
DIR="$(cd "$(dirname "$0")/.." && pwd)/maps"

ros2 run nav2_map_server map_saver_cli -f "$DIR/$NAME" --ros-args -p use_sim_time:=true -p save_map_timeout:=10.0  # 기본 2초는 짧아 가끔 실패

python3 - "$DIR/$NAME.yaml" "$START_X" "$START_Y" <<'EOF'
import sys, yaml
path, sx, sy = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
d = yaml.safe_load(open(path))
ox, oy, oyaw = d['origin']
d['origin'] = [round(ox + sx, 4), round(oy + sy, 4), oyaw]
d['image'] = d['image'].split('/')[-1]          # 상대 경로로 (다른 PC에서도 동작)
with open(path, 'w') as f:
    f.write(f"# 원점 보정: 매핑 시작점({sx}, {sy})만큼 이동 → 지도 좌표 = world 좌표\n")
    yaml.safe_dump(d, f, sort_keys=False)
print(f"원점 보정: ({ox:.3f}, {oy:.3f}) → ({d['origin'][0]:.3f}, {d['origin'][1]:.3f})")
EOF
echo "저장: $DIR/$NAME.yaml, $DIR/$NAME.pgm"

# 새 지도 파일을 install 폴더에 연결 (symlink-install은 빌드할 때 있던 파일만 연결하므로 다시 빌드해야 함)
WS="$(cd "$(dirname "$0")/../../.." && pwd)"
(cd "$WS" && colcon build --symlink-install --packages-select forklift_navigation >/dev/null) \
  && echo "다시 빌드 완료: install 폴더에 새 지도 연결됨" \
  || echo "⚠️ 다시 빌드 실패: 직접 'colcon build --symlink-install --packages-select forklift_navigation' 실행" >&2
