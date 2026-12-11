# 성민 1주차 분류 검증

분류 전용 Gazebo 월드에 11.25 m 컨베이어, 상단 카메라, 중심 간격 29 cm로 배치한 1 kg 상자 32개(색별 8개)를 올린다. ROS에서 벨트를 제어하고 상자의 색·좌표·yaw·추적 ID를 관찰한다.

## 실행

저장소 루트에서 실행한다.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select sorting_vision
source install/setup.bash
export ROS_DOMAIN_ID=81 GZ_PARTITION=sorting_bench
ros2 launch sorting_vision bench.launch.py
```

Gazebo 3D 창과 함께 실행하려면 위 launch 명령 끝에 `gui:=true`를 붙인다. 이미 서버 모드로 실행 중이면 해당 launch를 종료하고 다시 실행한다. GUI 모드는 WSL에서 Qt X11과 소프트웨어 렌더링을 사용한다.

다른 터미널에서도 ROS 환경을 불러오고 동일한 두 환경변수를 설정한다.

```bash
ros2 topic echo /sorting_bench/detections --once --full-length
ros2 topic pub --once /conveyor/cmd_vel std_msgs/msg/Float64 '{data: 0.1}'
ros2 topic echo /sorting_bench/detections --once --full-length
ros2 topic pub --once /conveyor/cmd_vel std_msgs/msg/Float64 '{data: 0.0}'
```

양수 명령을 보내면 상자가 world의 −y 방향으로 이동한다. 카메라를 벗어날 때까지 y와 추적 ID를 확인한다. `/vision/debug_image`에는 검출 사각형과 색·ID가 표시된다. 처음 상자 위치로 돌아갈 때는 벤치를 재실행한다.

## 핵심 구현

- 월드의 벨트는 Gazebo TrackController로 동작한다. 초기 4색 상자와 카메라 위치는 SDF에 정의한다.
- 비전 노드는 CameraInfo에서 초점 거리와 주점을 가져온다. HSV 마스크와 최소 면적 사각형으로 색과 긴 변을 검출한다.
- 카메라 중심에서 상자 윗면 높이 0.67 m로 투영한다. 긴 변의 두 끝을 world 좌표로 바꾸고 180° 주기로 yaw를 정규화한다.
- 같은 색의 가까운 검출을 프레임 사이에서 일대일로 연결한다. 촬영 시각 차와 위치 차로 속도를 계산한다.
- 벤치 검출 결과는 JSON으로 발행한다. 공동 `factory_interfaces`가 ROS 환경에 있으면 `/vision/detections`에도 `BoxDetection`으로 발행한다.

## 1주차 완료까지 남은 작업

1. UR10e·MoveIt의 추적 구간 양 끝과 뒤 팔레트 최원거리 칸 도달을 확인한다. 빈 손으로 −y 방향 0.1 m/s 동기 궤적도 측정한다.
2. 4컵 진공 그리퍼로 1 kg 상자를 윗면에서 집어 0.5 m 운반하고 놓는 동작을 20회 반복한다. 성공 횟수와 운반 중 낙하·위치 변화를 기록한다.
3. 수동 좌표로 정지 픽 한 번을 완주한 뒤 비전 좌표를 사용해 회전된 4색 상자를 각 팔레트에 배치한다.
4. 아래 D-106 비교에서 조명 외의 강건성 조건과 연속 추적·ROS 발행 지연을 검증하고 최종 결과를 기록한다.

## D-106 비전 모델 비교

상단 카메라의 원본 RGB와 Gazebo 상자 모델의 실제 위치·yaw를 함께 저장한다. 상자 윗면 네 모서리가 화면에 들어온 경우만 정답으로 저장하고, 카메라 중앙 구간의 상자에 대해 색·위치·각도 오차를 비교한다. 세 후보 모두 같은 PNG와 정답을 사용한다.

1. 별도 ROS 도메인과 Gazebo 파티션에서 위의 `bench.launch.py`를 켠다. 자동 컨베이어는 기본값인 `false`로 둔다.
2. 같은 환경을 설정한 두 번째 터미널에서 아래 명령을 실행한다. 캡처가 RGB와 Gazebo 자세를 수신하면 벨트를 0.10 m/s로 움직인다. `capture`의 대상 폴더는 새 경로여야 한다. 다음 촬영 전 벤치를 다시 띄워 상자의 초기 위치를 복원한다.

   ```bash
   ros2 run sorting_vision compare_vision.py capture experiments/d106/test --duration 95 --interval 0.9
   ros2 run sorting_vision compare_vision.py hsv experiments/d106/test
   ros2 run sorting_vision compare_vision.py hsv-belt experiments/d106/test
   ```

3. 조건을 나눠 별도로 촬영한 `train`, `val`, `robust` 폴더를 같은 루트에 두고 `prepare`를 실행한다. `obb`에는 색 클래스와 회전 박스, `hybrid`에는 상자 한 클래스의 축 정렬 박스 라벨을 생성한다. 학습은 `train`, 체크포인트 선택은 `val`을 사용한다. 최종 평가에는 `test`와 `robust`를 사용한다.

   ```bash
   ros2 run sorting_vision compare_vision.py prepare experiments/d106
   ```

4. YOLO 평가에는 ROS Python 패키지를 볼 수 있는 별도 가상환경과 Ultralytics CPU 환경이 필요하다. 아래는 가중치를 `experiments/d106/training` 아래에 저장하고 320 입력으로 학습한 경우다. 다른 입력 크기로 학습했다면 `--imgsz`에 그 크기를 지정한다.

   ```bash
   python src/sorting_vision/scripts/compare_vision.py hybrid experiments/d106/test \
     --weights experiments/d106/training/hybrid/weights/best.pt
   python src/sorting_vision/scripts/compare_vision.py obb experiments/d106/test \
     --weights experiments/d106/training/obb/weights/best.pt
   ```

각 촬영 폴더의 `*_metrics.json`에서 검출 누락, 색 혼동, 평균·최대 위치 및 각도 오차, CPU 검출 시간을 확인한다. 정확도 분모는 해당 구간의 전체 정답 상자 관측 건수이며, 누락은 오답으로 계산한다. 검출 시간은 이미지를 메모리에 읽어 둔 상태에서 측정한다. D-106의 ROS 촬영→발행 지연과 추적 ID는 온라인 시험에서 별도로 측정한다.

2026-12-04 Gazebo 1차 비교는 학습 263장, 검증 60장, 기본 시험 96장, 어두운 조명 시험 94장으로 수행했다. 아래 쌍은 기본 조명 / 어두운 조명 순서다.

| 후보 | 색 정확도 | 평균 위치 오차 | 평균 각도 오차 | 오검출 |
|---|---:|---:|---:|---:|
| HSV | 100% / 100% | 5.11 / 5.21 mm | 0.01 / 0.01° | 96 / 94 |
| YOLO+HSV | 100% / 100% | 4.81 / 4.91 mm | 0.01 / 0.06° | 0 / 0 |
| YOLO-OBB | 91.33% / 95.41% | 8.51 / 6.48 mm | 11.51 / 14.02° | 4 / 13 |

HSV의 오검출 190건은 모두 벨트 밖의 같은 파란 팔레트였다. 분석용 `hsv-belt`에서 검출 중심을 벨트 폭(x=0.55~0.95 m)으로 제한하니 두 시험 모두 196/196, 오검출 0건이었다. 이 구성을 우선 검증 후보로, YOLO+HSV를 대안으로 둔다. 최종 채택을 위해 가림·새 방해물·광원 방향 변경과 연속 추적, ROS 발행 지연을 검증한다. 원본 영상과 상세 결과는 로컬 `experiments/d106`에 저장했다.

### D-106 ROS 실시간 검증

비전 노드의 `belt_only` 기본값은 `true`다. 벨트 밖 검출을 추적에 넣기 전에 걸러내며, 비교 시험에서만 `belt_only:=false`를 사용한다. `timing_diagnostics:=true`는 `/sorting_bench/vision_timing`에 촬영 시각과 발행 직전 시각을 같은 ROS 시계로 기록한다.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=178 GZ_PARTITION=d106_live_baseline
ros2 launch sorting_vision bench.launch.py timing_diagnostics:=true
```

같은 ROS 환경과 두 환경 변수를 설정한 두 번째 터미널에서 아래를 실행한다. 녹화기가 준비되면 벨트에 0.10 m/s를 명령한다. `--duration`은 시뮬레이션 초이며, 출력 파일은 새 경로를 사용한다.

```bash
mkdir -p experiments/d106/live
ros2 run sorting_vision verify_vision_live.py capture experiments/d106/live/trial.json --duration 110
ros2 run sorting_vision verify_vision_live.py score experiments/d106/live/trial.json
```

채점은 카메라 중앙 구간의 정답 관측을 대상으로 한다. 도착 예측은 상자별로 기준선 `y=0.35 m` 약 25 cm 앞에서 발행한 메시지를 선택하고, 예상 시각의 Gazebo 실제 위치를 보간해 오차를 계산한다. 조명·가림·방해물 월드는 같은 런치에 `world_file:=절대경로`로 지정한다. 이번 실험용 월드와 결과는 로컬 `experiments/d106/live`에 있다.

2026-12-07 기본 단독 시험에서는 32개가 평가 구간에 들어오기 전부터 나갈 때까지 기록했다. 색 정확도 100%, 오검출과 ID 변경 각각 0회, 촬영→발행 최대 지연 38 ms를 기록했다. 도착 위치 오차는 평균 29.34 mm, 최대 29.82 mm로 10 mm 기준을 초과했다. 이전 병렬 기본 시험과 조명 조건에서도 ID 변경이 관측됐다. D-106 최종 채택은 보류하며, 조건별 수치는 `experiments/d106/live/RESULTS.md`에서 확인할 수 있다.

ETA 보정은 조명 시험의 RGB·Gazebo 자세를 같은 시각 기준으로 맞춰 얻었다. 검출 y가 0.50~0.75 m일 때만 기울기와 절편을 ETA 위치에 적용하고, 같은 기울기를 ETA 속도에 곱한다. 속도는 같은 트랙의 최근 약 0.5초 내 좌표 변화 기울기의 중앙값을 사용한다. `BoxDetection.position`과 `velocity`는 기존 방식의 값이다. 다른 카메라 기하에서 보정을 끄려면 비전 노드의 `calibrate_eta`를 `false`로 지정한다.

0.5초보다 긴 짧은 누락은 기존 트랙의 이동 속도가 확인된 경우에 한해, 같은 색이 예상 위치 40 mm 이내에 돌아오면 연결한다. 최대 연결 시간은 1.05초다. 검증 도구의 `id_switch_events`는 ID 전환 직전과 직후의 촬영 시각과 그 사이 처리 프레임 수를 기록한다.

보정 후 기본·조명 변화·병렬 실행에서 각각 32개가 평가 구간을 통과했다. 네 실행의 ETA 최대 오차는 0.47~0.76 mm였고, 예측 누락·ID 변경·ID 교환은 모두 0회였다. 이전 조명·병렬 기록을 최종 추적 코드로 재생한 비교와 시험별 수치는 로컬 `experiments/d106/eta/RESULTS.md`에 있다.

## UR10e 4컵 진공 그리퍼 미리보기

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select sorting_vision
source install/setup.bash
QT_QPA_PLATFORM=xcb LIBGL_ALWAYS_SOFTWARE=1 ros2 launch sorting_vision vacuum_arm.launch.py
```

별도 Gazebo 월드에서 UR10e에 장착한 진공 그리퍼 형상과 충돌 형상을 확인한다.
컵 네 개는 2×2 직사각형의 모서리에 놓인다. 컵 중심 간격은 120 × 70 mm이고 바깥 지름까지 포함한 크기는 150 × 100 mm이다. 배열의 긴 방향을 상자 윗면의 긴 변과 맞춘다. 공통 접촉면의 중심이
`gripper_tcp`이며, `tool0`에서 도구의 +Z 방향으로 70 mm 떨어져 있다.
진공 부착·해제와 MoveIt 경로 실행은 아래의 통합 실행에서 사용한다.

## UR10e와 분류 벤치 통합 실행

기존 벤치나 그리퍼 미리보기를 종료한 다음 실행한다.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select sorting_vision
source install/setup.bash
export ROS_DOMAIN_ID=81 GZ_PARTITION=sorting_bench
ros2 launch sorting_vision sorting_arm_bench.launch.py gui:=true
```

RViz에서 목표 자세를 드래그해 계획을 보려면 위 명령에 `rviz:=true`를 붙인다.
RViz는 Gazebo와 MoveIt에 사용한 동일한 URDF 및 SRDF를 실행 설정에서 받는다. `Gazebo sorting bench` 표시에서 월드 SDF의 컨베이어, 지지대, 팔레트와 Gazebo 실시간 위치를 반영한 4색 상자를 볼 수 있다. RViz 마커는 시각화용이며 기존 MoveIt 충돌 장면 적용 방식은 별도로 유지된다.

Gazebo에서 바닥에 고정한 UR10e, 2×2 진공 그리퍼, 컨베이어, 카메라, 분류용 팔레트 네 장을 같은 월드에 띄운다. 이 벤치에서 컨베이어 중심은 월드 x=0.75 m이고 벨트 상면은 z=0.55 m이다. 분류 벤치에서 팔레트는 상판의 크기와 적재 높이를 맞춘 단순 충돌체다.

다른 터미널에서 ROS 환경과 같은 `ROS_DOMAIN_ID`를 설정한 후 도달 계획을 요청한다.

```bash
ros2 service call /sorting_reach_check/check_center std_srvs/srv/Trigger '{}'
ros2 service call /sorting_reach_check/check_inlet std_srvs/srv/Trigger '{}'
ros2 service call /sorting_reach_check/check_outlet std_srvs/srv/Trigger '{}'
ros2 service call /sorting_reach_check/check_rear_red std_srvs/srv/Trigger '{}'
ros2 service call /sorting_reach_check/check_rear_green std_srvs/srv/Trigger '{}'
```

이 서비스는 벨트와 팔레트를 MoveIt 충돌 장면에 추가하고 현재 관절 자세에서 목표 자세까지 계획한다. `MoveIt result: 1`은 계획 성공이다. 실제 궤적 실행, 상자와 적재물의 동적 충돌 검사, 흡착·해제, 정지 픽은 이 서비스의 검증 범위 밖이다.

### 픽 위치에서 컨베이어 자동 정지

`sorting_arm_bench.launch.py`는 기본적으로 벨트를 0.22 m/s로 움직인다.
상자 중심이 팔 앞의 픽 위치(월드 x=0.75 m, y=0 m 부근)에 들어오면 정지한다.
Gazebo의 Entity Tree에서 앞 상자를 선택해 벨트 밖으로 옮기거나 삭제하면
픽 구역이 0.3초간 비어 있는 것을 확인한 뒤 벨트가 재출발한다.
다음 상자가 들어오면 같은 동작을 반복한다.

자동 제어는 Gazebo의 논리 카메라에서 픽 구역 점유 여부를 읽는다.
RGB 카메라 영상과 상자 흡착 로직은 별도로 동작한다.
수동 ROS 속도 명령을 시험할 때는 launch에 `auto_conveyor:=false`를 붙인다.

### 정지 상자 픽 실행

통합 실행에서 첫 상자가 팔 앞에 도착해 벨트가 멈출 때까지 기다린다.
다른 터미널에서 같은 ROS 도메인을 설정한 뒤 한 번 호출한다.

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=81
ros2 service call /sorting_vacuum_pick/pick std_srvs/srv/Trigger '{}'
```

논리 카메라로 현재 상자의 색·위치·회전각을 읽고 MoveIt으로 접근, 하강, 들어 올리기, 색별 팔레트로 이동, 내려놓기, 후퇴를 실행한다.
흡착 전에는 컵 중앙과 상자 윗면의 위치 및 컵의 하향 자세를 검사한다.
Gazebo의 고정 관절로 진공 부착과 해제를 모사한다. 흡착 waypoint는 컵 충돌 형상이 상자에 파고들지 않도록 상자 윗면에서 12 mm 위로 둔다. 운반 전에 그리퍼 TCP를 바닥 기준 0.96 m까지 수직으로 올리고 운반 경로에도 높이 하한을 적용한다.
별도 논리 카메라가 읽은 주변 상자와 그리퍼에 부착한 상자는 MoveIt 충돌 검사에 포함한다.
뒤 팔레트로 내려가는 직선 경로를 끝까지 계산할 수 없으면 상자를 든 채 팔레트 위 접근 자세로 재계획한다. 팔이 후퇴할 때까지 컨베이어를 정지시킨 뒤 다음 상자를 보낸다.
상자 위 접근 자세만 Gazebo에서 확인하려면 같은 조건에서
`ros2 service call /sorting_vacuum_pick/preview_approach std_srvs/srv/Trigger '{}'`를 호출한다.
팔은 접근 자세를 유지하며, 픽 구역에 상자가 있으므로 벨트도 멈춰 있다.

한 호출은 상자 하나를 처리한다. 실패하면 벨트가 정지 상태를 유지하므로 로그의 실패 단계를 확인하고 벤치를 재시작한다.
기존 컨베이어 단독 동작은 `vacuum_pick:=false`로 확인할 수 있다.

### 1주차 동작 검증

새 벤치를 실행하고 같은 ROS 도메인의 두 번째 터미널에서 다음 명령을 사용한다.
첫 상자가 멈추면 픽을 요청하고, 후퇴 후 Gazebo가 보고한 상자 중심이 해당 팔레트 위에 있는지 확인한다.
파랑 여덟 개를 연속으로 처리한 뒤 빨강·초록·노랑도 각각 여덟 개씩 처리한다. 색별 680 × 400 mm 팔레트의 긴 방향으로 상자의 짧은 변을 맞춰 네 개를 한 줄에 놓고, 같은 위치에 네 개를 2단으로 쌓는다. 상자 사이 여유는 25 mm다. 검증은 각 칸 중심과 단 높이를 Gazebo에서 확인한다. 이미 픽을 수행한 월드는 재시작하거나 아래의 `--resume`을 사용한다.

```bash
ros2 run sorting_vision verify_week1.py
# 파랑 첫 두 상자만 확인
ros2 run sorting_vision verify_week1.py --count 2
# 파랑 2단 전체만 확인
ros2 run sorting_vision verify_week1.py --count 8

# 같은 월드에서 이미 배치된 색을 건너뛰고 나머지 확인
ros2 run sorting_vision verify_week1.py --resume
```

빈 그리퍼의 벨트 동기 궤적은 별도로 시험한다. 시험 중 벨트를 정지하고,
상자 위에서 월드 −y 방향으로 0.30 m 직선을 계획한다. 계획의 중간 구간 목표 속도는
0.10 m/s이며, 실제 TCP의 중간 구간 평균 속도와 목표 차이를 출력한다.

```bash
ros2 service call /sorting_vacuum_pick/check_belt_sync std_srvs/srv/Trigger '{}'
```

### 1주차 실제 도달·진공 운반 반복 시험

`verify_arm_week1.py`는 분류 전용 벤치에서 사용하는 시험 실행 파일이다. 기존 런치의 기본 실행 파일은 `vacuum_pick.py`다. 시험용 월드는 상자 하나를 남기고 나머지 상자를 작업 범위 밖에 놓은 복사본을 사용한다. 결과 파일에는 새 경로를 지정한다.

| 시험 | 설정 | 기록 |
|---|---|---|
| 실제 도달 | `trial_mode:=reach`, 시험 상자 `y=0.00 m` | 추적 양 끝과 뒤쪽 두 팔레트의 실제 최원거리 칸 목표 및 TCP 오차 |
| 진공 운반 | `trial_mode:=carry trial_count:=20`, 시험 상자 `y=0.25 m` | 실제 수평 거리, 운반 중 상자와 TCP의 최대 상대 위치 변화, 흡착 상태, 안착 오차 |

시험 월드를 새로 만들 때는 `verify_rgb_pick.py --color blue --make-world`로 복사본을 생성하고 복사본의 `box_blue` 자세를 지정한다.

```bash
mkdir -p experiments/week1_arm
ros2 run sorting_vision verify_rgb_pick.py --color blue --make-world \
  src/sorting_vision/worlds/sorting_bench.sdf experiments/week1_arm/carry.sdf
python3 - <<'PY'
from pathlib import Path
import xml.etree.ElementTree as ET

path = Path("experiments/week1_arm/carry.sdf")
world = ET.parse(path)
world.find("world/model[@name='box_blue']/pose").text = "0.75 0.25 0.611 0 0 1.45"
world.write(path, encoding="utf-8", xml_declaration=True)
PY
```

```bash
export ROS_DOMAIN_ID=185 GZ_PARTITION=week1_arm_carry
ros2 launch sorting_vision sorting_arm_bench.launch.py auto_conveyor:=false \
  world_file:="$PWD/experiments/week1_arm/carry.sdf" \
  pick_executable:=verify_arm_week1.py trial_mode:=carry trial_count:=20 \
  trial_report:="$PWD/experiments/week1_arm/carry_repeat.jsonl"
```

운반은 기존 하향 흡착 정렬 로직으로 1 kg 상자를 들어 올린 뒤, 자세를 유지한 채 월드 −y 방향으로 0.50 m 이동한다. 벨트에 내려놓고 후퇴한 다음 Gazebo에서 상자를 원래 시작점으로 되돌린다. 이 시험의 상대 위치 변화는 Gazebo 고정 관절의 부착 상태를 측정한다. 실물 진공 압력과 실물 상자 미끄러짐은 별도 검증 대상이다.

2026-12-07 Gazebo 검증에서 지정 지점 네 곳의 실제 TCP 위치 오차는 2.17~7.32 mm였다. 빈 그리퍼 속도는 0.102, 0.101, 0.102 m/s였다. 1 kg 상자 운반은 20/20회 성공했고 관측된 낙하는 0회였다. 운반 중 최대 상대 위치 변화는 0.661 mm였다. 실제 목표 좌표와 회차별 기록은 로컬 `experiments/week1_arm/RESULTS.md`에 있다.

이 서비스 기반 시험의 정지 픽은 Gazebo 논리 카메라의 상자 자세를 사용한다.
RGB 검출을 픽 요청에 쓰는 시험은 아래 절차로 실행한다.

### RGB 검출로 정지 픽 요청 검증

분리된 Gazebo 벤치에서 회전된 파랑·빨강·초록·노랑 상자를 한 개씩 픽 스테이션에 보낸다.
시험 월드는 원본 벤치 파일을 복사해 상자 간격을 벌리고, 다른 상자들은 작업 구역 밖에 둔다.
팔 동작은 기존 `/arm/pick_place` 액션을 통해 실행한다.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to sorting_vision
source install/setup.bash
mkdir -p experiments/rgb_pick
ros2 run sorting_vision verify_rgb_pick.py --make-world \
  src/sorting_vision/worlds/sorting_bench.sdf experiments/rgb_pick/four_cartons.sdf
export ROS_DOMAIN_ID=176 GZ_PARTITION=sorting_rgb_trial
ros2 launch sorting_vision sorting_arm_bench.launch.py \
  world_file:="$PWD/experiments/rgb_pick/four_cartons.sdf" belt_speed:=0.10
```

두 번째 터미널에서 같은 ROS 환경과 두 환경 변수를 설정한다. 벤치가 시작하자마자 검증 노드를 실행해 첫 상자 관측을 놓치지 않는다. 출력 파일은 새 경로를 사용한다.

```bash
ros2 run sorting_vision verify_rgb_pick.py --report experiments/rgb_pick/trial.jsonl
```

픽 요청에는 RGB의 색·ID·x·z·yaw를 사용한다. 카메라 시야 밖의 정지 지점은 기존 정지 센서의 작동 경계에 대응하는 고정 `y=0.10 m`로 투영한다. Gazebo 실제 위치와 yaw는 오차 기록과 최종 적재 검증에 사용한다. 팔 서버는 기존 방식으로 최종 흡착 정렬을 수행한다. 검증기는 색별 첫 칸의 중심과 단 높이를 확인한다.

한 색만 분리해 원인을 확인하려면 월드 생성과 검증 명령에 모두 `--color red`처럼 색을 지정한다. 새 월드와 보고서 경로를 사용하고, 이전 벤치를 종료한 뒤 새 벤치를 띄운다.

Gazebo 검증에서 네 색 각각의 첫 칸 적재를 확인했다. RGB 요청의 위치 오차는 9.52~14.97 mm, 각도 오차는 최대 0.013°였다. 첫 연속 시험에서 파랑 적재 후 빨강은 팔레트 위 하강 경로 계산이 중단됐으며, 새 벤치에서 빨강 단독 적재는 통과했다. 상세 결과는 로컬 `experiments/rgb_pick/RESULTS.md`에 있다.

### 팀 ROS 인터페이스 연동

공동 `factory_interfaces`가 빌드된 작업공간의 `install/setup.bash`를 불러온 뒤 분류 벤치를 실행한다. 동일 ROS 도메인의 관제나 분류 클라이언트가 아래 인터페이스를 사용할 수 있다. 공통 패키지가 없어도 기존 벤치 명령은 동작한다.

| 인터페이스 | 분류 벤치 제공 동작 |
|---|---|
| `/vision/detections` | RGB 카메라의 색, 월드 좌표, yaw, 촬영 시각, 추적 ID, 속도, 추적 구간 도착 예상 시각을 `BoxDetection`으로 발행한다. 위치 예측이 불가능하면 ETA는 0이다. |
| `/arm/pick_place` | `PickPlace` 액션으로 멈춘 상자를 집는다. 대문자 색상, `stop_and_pick=true`, 첫 단 두 칸은 `slot_index=0,3`, 두 번째 단 두 칸은 `slot_index=6,9`를 사용한다. 요청 위치와 각도가 픽 위치의 상자와 일치할 때만 움직인다. 최종 흡착 정렬에는 벤치의 Gazebo 자세를 사용한다. |
| `/inventory` | `Inventory`를 1 Hz와 상태 변경 시 발행한다. 색 순서는 파랑·빨강·초록·노랑이며 배치 완료 후 해당 색 수량이 증가한다. 분류 벤치의 초기 팔레트 4장과 출고장 4칸을 기준으로 표시한다. |

지게차 반출 예약·재고 차감과 전체 월드 통합은 지게차의 `FetchZone` 서버 및 팔레트 상태와 연결해야 한다. `StartSorting`, 이동 중 추적 픽, 팔레트 여러 칸 적재는 현재 벤치 액션 범위에 포함되지 않는다.

### 시뮬레이션 속도 설정

`sorting_arm_bench.launch.py`의 기본값은 `belt_speed:=0.22` m/s와 `arm_speed:=0.42`이다. Gazebo의 실시간 배율 목표는 2.0이며, 실제 배율은 컴퓨터와 렌더링 부하에 따라 달라진다.
`arm_speed`는 접근·운반에서 MoveIt 관절 속도 한계에 곱하는 비율이며, 흡착 직전 수직 접근의 설정은 그대로 사용한다.
속도를 낮춰 비교하려면 실행 인자로 `belt_speed:=0.15 arm_speed:=0.24`를 지정한다. 운반 TCP 높이는 0.90–0.96 m로 설정하며, 멀리 떨어진 뒤쪽 끝 칸은 팔의 도달 범위를 확보하기 위해 0.90 m를 사용한다. 픽 노드 로그의 `arm cycle`은 접근 계획부터 후퇴 완료까지 벽시계 시간이다.

## 2주차 파란 상자 한 개 이동 픽 시험

분류 전용 Gazebo 시험이다. 원본 월드의 파란 상자 하나를 `x=0.75 m, y=0.68 m`에 두고 나머지 상자는 벨트 밖에 둔 월드 복사본을 사용한다. 기본 분류 런치에는 기존 정지 픽 노드가 사용된다.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select sorting_vision
source install/setup.bash
export ROS_DOMAIN_ID=193 GZ_PARTITION=moving_pick_trial
ros2 launch sorting_vision sorting_arm_bench.launch.py auto_conveyor:=false \
  world_file:="$PWD/experiments/moving_pick/world.sdf" \
  pick_executable:=verify_moving_pick.py trial_mode:=moving_preview \
  trial_report:="$PWD/experiments/moving_pick/preview_repeat.jsonl"
```

예비 시험은 흡착을 끈 상태에서 실행한다. 실제 시험은 새 월드를 실행해 `trial_mode:=moving_pick`과 새 보고서 경로를 지정한다. 월드 복사본은 `verify_rgb_pick.py --color blue --make-world`로 만든 뒤 `box_blue`의 초기 y를 조정할 수 있다.

RGB의 보정 구간 ETA로 궤적 시작 시각을 계산한다. MoveIt 직선 궤적은 벨트의 이동 거리와 시간에 맞춰 다시 시간표를 매긴다. Gazebo 자세는 접촉 허용 범위와 배치 결과 검증에 사용하며, 흡착 성공 후에는 기존 파랑 팔레트 운반·배치 동작을 사용한다. 검증 대상은 한 개의 파란 상자와 고정 벨트 명령 0.10 m/s다. 오류 시 시험 벨트를 정지한다.

### 파랑 이동 픽 자동 요청 시험

같은 격리 월드에서 위 런치의 `trial_mode`를 `moving_auto`로 지정하고, `pick_station_bridge:=true`를 추가한다. 정지 픽 전환을 검증하려면 새 월드에서 `trial_mode:=moving_fallback`을 사용한다. 이 모드는 동기 하강 직전 실패를 의도적으로 넣어, 같은 상자를 기존 스테이션에 정지시킨 뒤 정지 픽을 실행한다.

같은 ROS 도메인의 다른 터미널에서 아래 명령을 실행한다.

```bash
ros2 run sorting_vision verify_moving_manager.py --ros-args -p use_sim_time:=true \
  -p shadow:=false -p report:="$PWD/experiments/moving_pick/manager_repeat.jsonl"
```

```bash
ros2 service call /sort_manager/start factory_interfaces/srv/StartSorting '{target_count: 1}'
ros2 topic echo /inventory --qos-durability transient_local
```

`shadow:=true`는 RGB에서 생성한 요청 후보만 기록한다. 실제 시험에서는 분류 시작 시 벨트가 정지해 있으므로 요청에는 현재 RGB 자세와 ID를 넣고, 팔 서버가 벨트를 시작한 뒤 다음 RGB 메시지의 유효한 ETA를 사용한다. 분류 관리자는 결과 수신 후 상자 위치까지 확인해 재고를 1회 갱신한다. 이 구성은 파란 상자 한 개를 검증하는 벤치용이며, 공용 월드 분류 관리자와 나머지 색상은 별도 통합 대상이다.

`trial_mode:=moving_continuous`는 팔레트 배치와 재고 확인 이후에도 벨트 명령을 0.10 m/s로 유지한다. 이 모드에서는 하강 전 교차점을 놓치면 정지 픽을 요청하지 않고 상자가 지나가게 둔다. 팔 실행이나 흡착에서 복구가 필요한 오류가 발생하면 벨트를 정지한다. 시험을 종료하면 해당 Gazebo 벤치도 종료한다.

### 네 색 이동 픽 격리 시험

팔 런치와 시험용 분류 관리자에 동일한 `trial_color`를 지정한다. 단독 검증에는 `blue`, `red`, `green`, `yellow` 중 하나를 사용하고 해당 상자 하나만 벨트에 놓는다. 색별 첫 칸의 안착을 확인한 후 해당 색 재고를 한 번 증가시킨다. 동기 상승 뒤에는 정지 픽과 같은 색별 운반·배치 함수를 호출한다. 초록은 승인된 직선 운반의 인계 위치에 가깝도록 동기 하강과 상승의 시작점을 앞당긴다.

한 월드에서 연속 검증할 때는 팔 런치에 `trial_mode:=moving_continuous trial_color:=all`, 시험용 관리자에 `-p trial_color:=all`을 준다. 파랑을 벨트에 두고 나머지 상자는 벨트 밖에 주차한 월드에서 `target_count: 4`로 한 번 시작한다. 관리자가 직전 상자의 팔레트 안착을 확인한 뒤 다음 색을 상류에 공급한다. 컨베이어는 적재 사이에도 구동한다. 이 시험은 순차 투입을 검증한다.

## 공용 월드에서 지게차와 연동

### 분류 업무 화면과 상자 질량

공용 월드에서 2·5·8·10 kg 상자를 차례로 공급하려면 `carton_mass_sequence`를 지정한다.
색상은 기존 분류 순서로 결정되고, 질량은 작업 완료 수량에 따라 주어진 순서를 반복한다.
한 질량만 시험하려면 `carton_mass_sequence:=5`처럼 지정한다. 생략하면 기존 1 kg 설정을 사용한다.

```bash
ros2 launch sorting_vision integrated_factory.launch.py moving_mode:=moving \
  carton_mass_sequence:=2,5,8,10
```

같은 ROS 도메인의 GUI 터미널에서 `ros2 run sorting_vision sorting_work_gui.py`를 실행한다.
업무 화면은 수량 입력, 분류 시작·정지, 색별 개수, 상단 RGB 디버그 영상을 제공한다.
현재 상자 행에는 공급된 Gazebo 모델명, 연결된 RGB 추적 ID, 모델 설정 질량(kg)이 표시된다.
모델과 RGB 검출의 위치가 아직 일치하지 않으면 추적 ID는 확인 중으로 표시된다.
질량 표시는 SDF 설정값이다. 질량별 흡착과 운반은 별도 시험으로 확인한다.

업무 화면 입력란에는 `현재 상자 무게`, `파랑 팔레트 총무게`, `파랑 전체 반출`을
입력할 수 있다. 팔레트 합계는 안착이 확인된 상자만 포함하며 팔레트 자체의 질량은 제외한다.
반출 확인창에서 수량과 상자 합계를 확인하고 [반출]을 눌러야 공용 분류 관리자가 반출을 요청한다.

가상 흡착 한도는 `suction_capacity_n`으로 설정한다. 예를 들어
`carton_mass_sequence:=2,5,8 suction_capacity_n:=120`은 120 N의 시험 한도를 사용한다.
필요 유지력은 상자 질량 × 9.80665 × `suction_safety_factor`이며, 기본 계수는 2.0이다.
업무 화면의 상자별 흡착력 행에는 현재 상자의 무게, 필요 흡착력, 픽 허용 여부가
표시된다. 가용 흡착력은 별도 행에 표시된다. 통합 런치에서
`carton_mass_sequence:=random suction_capacity_n:=220.0`을 지정하면
2·5·8·10kg을 네 개 단위로 섞어 투입하고 네 무게의 정상 상자를 적재할 수 있다.
필요 힘은 안전계수 2.0에서 각각 39.2·98.1·156.9·196.1N이다.
한도 미설정 시 기존 동작을 사용한다. 검사 범위는 Gazebo의 정적 하중 판정이다.

### 공용 월드 이동 픽 시험

`integrated_factory.launch.py`의 `moving_mode` 기본값은 `off`다. `shadow`에서는 공용 월드에서 실제 상자와 팔레트를 확인하고 RGB ID, 목표 칸, 좌표를 기록한다. 팔에 픽 액션은 보내지 않는다. `moving`에서는 상자를 한 개씩 공급하고, RGB 추적 ID와 색별 다음 빈 칸을 기존 `/arm/pick_place`로 전달한다. 분류 관리자가 분류를 허가하고 팔의 상태 신호가 유효한 동안 컨베이어는 투입·픽·적재 사이에도 0.10 m/s를 유지한다. 팔레트 실측을 확인한 뒤 기존 재고 갱신을 실행한다.

지게차를 제외하고 분류 체인만 검증할 때는 아래처럼 실행한다. 통합 런치가 생성하는 월드에는 실제 UR10e를 배치하므로 임시 받침대를 제외한다.

```bash
mkdir -p experiments/factory_moving
ros2 launch sorting_vision integrated_factory.launch.py start_forklift:=false \
  headless:=true moving_mode:=shadow
```

동일한 ROS 도메인의 다른 터미널에서 `/sort_manager/start`에 `target_count: 1`을 호출한다. 실제 동작 시험은 새 월드에서 `moving_mode:=moving`과 새 `moving_report` 경로를 지정한다. `shadow`는 파랑 1개로 제한한다. `moving`에서 `target_count: 4`는 파랑·빨강·초록·노랑을 한 개씩 공급한다. 새 월드에서 `target_count: 12`는 파랑 4·빨강 3·초록 2·노랑 3개의 배치를 목표로 한다. 교차 시점을 놓치면 작업 오류를 기록한다. 품질 수거함이 활성화된 경우 하강 전 교차 실패 상자는 수거함으로 보내고, 그 외에는 정지한다. 반출 예약, 작업자 정지, 장비 상태 신호 누락 시에도 벨트 구동을 해제한다.

현재 통합 런치는 시험용입니다. 독립 벤치의 32개 적재 검증과 별도로,
공용 월드에서 적재·반출·재적재까지 이어지는 물리 시험을 통과해야 합니다.

통합 브랜치에서 공용 패키지, 분류 셀 및 지게차를 함께 빌드합니다.
WSL의 Nav2 및 twist_mux 설치는 저장소 루트의 환경 설정을 따릅니다.

```bash
cd ~/factory_amr_nav
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to factory_bringup sorting_vision safety_monitor --symlink-install
source install/setup.bash
export ROS_DOMAIN_ID=81 GZ_PARTITION=factory_integration
ros2 launch sorting_vision integrated_factory.launch.py headless:=false with_person:=false
```

분류 셀을 실행하면 실제 UR10e 베이스와 같은 위치에 있는 공용 월드의 임시 받침대가 겹친다.
기본값인 `pedestal_collision:=false`는 런치 중 생성되는 월드 복사본에서 해당 받침대 모델을 제외한다.
이전 충돌 상태를 비교할 때는 같은 명령에 `pedestal_collision:=true`를 추가해 받침대를 불러온다.


통합 런치는 팀의 월드 파일과 지게차 런치를 재사용하고 분류용 런치를 포함합니다.
시뮬레이션 실행에만 적용되는 충돌 엔진 설정은 임시 월드에 기록합니다.
분류 런치는 기존 `factory` 월드에 구동 벨트와 카메라·UR10e를 추가합니다.
팔레트 좌표는 공용 `zone_poses.yaml`을 읽습니다. 공용 600 mm 팔레트에는
140 mm 간격으로 상자를 놓습니다. 분류 관리자는 상자를 한 개씩 공급하고,
정지 픽과 실제 적재 위치를 확인한 뒤 재고에 반영합니다.

다른 터미널에서도 같은 ROS 도메인과 Gazebo 파티션을 사용합니다.

```bash
source /opt/ros/jazzy/setup.bash
source ~/factory_amr_nav/install/setup.bash
export ROS_DOMAIN_ID=81 GZ_PARTITION=factory_integration
ros2 topic echo /inventory
```

파랑 한 개를 적재한 뒤 반출하고, 새 팔레트에 다시 한 개를 쌓는 확인 절차입니다.

```bash
ros2 service call /sort_manager/start factory_interfaces/srv/StartSorting "{target_count: 1}"
# counts 첫 항목이 1이 된 뒤
ros2 service call /sort_manager/fetch_blue std_srvs/srv/Trigger "{}"
# counts 첫 항목이 0, reserved가 false, outbound_free가 3이 된 뒤
ros2 service call /sort_manager/start factory_interfaces/srv/StartSorting "{target_count: 1}"
```

반출 요청은 `/sort_manager/fetch_blue`, `fetch_red`, `fetch_green`, `fetch_yellow`로
보냅니다. 분류 관리자가 벨트를 막고 팔을 대피시킨 다음 팀원의
`/forklift/fetch_zone` 액션을 호출합니다. 지게차가 결과 수량을 읽을 때까지
기존 적재 수량을 유지합니다. 미션 성공과 빈 팔레트의 새 세대를 실제로 확인하면
해당 재고를 0으로 바꾸고 예약을 풉니다. 이동 중 실패하면 예약을 유지하고
정지 상태에서 Gazebo의 팔레트 위치를 확인할 수 있게 오류를 기록합니다.

`/sort_manager/pause` 또는 `/sort_manager/stop`으로 새 상자 투입을 멈출 수
있습니다. 진행 중인 팔 동작이나 반출은 완료될 수 있습니다.
`/sort_manager/resume`은 중단한 수량 목표를 이어서 처리합니다.
기존 `sorting_arm_bench.launch.py`와 독립 32개 검증 방식도 사용할 수 있습니다.

현재 공급 상자는 색상별 8개이며, 공용 지게차 설정의 팔레트 세대 수를
따릅니다. 다음 빈 팔레트 세대가 없으면 반출 요청을 시작하기 전에 거절합니다.
통합 시험은 먼저 `with_person:=false`에서 진행합니다.

### 팔레트 1단 승인 반출

통합 런치에 `first_layer_dispatch:=true`를 지정하면 색별로 네 상자가
안착했을 때 업무 화면에 1단 반출 대기와 상자 무게 합계가 표시됩니다.
예를 들어 `파랑 전체 반출`을 입력하고 확인창에서 승인합니다.
진행 중인 픽이 있으면 반출 요청을 대기시킨 뒤 팔이 대기 자세에 도달하면
기존 지게차 반출을 시작합니다. 출고와 교체 팔레트를 확인한 뒤 해당 색 재고를
초기화하고, 기존 분류 목표에 남은 상자가 있으면 새 팔레트부터 이어갑니다.

### 상자 이송 경로 유지

정지 픽과 공용 월드 이동 픽의 운반 경로 기준 영상은
`experiments/videos/sorting_32_smooth_final.mp4`입니다. 네 색상 각 8개에
영상과 같은 경유점, 운반 높이, 흡착 방향, 하강 순서를 적용합니다.

파랑은 지정 높이에서 팔레트로 직접 이동합니다. 빨강은 팔 옆 지정 경유점을
지나 뒤쪽 팔레트로 이동합니다. 초록은 지정 측면 경유점까지 직선으로 이동하며,
노랑은 팔레트 위까지 직선으로 이동합니다. 빨강 5번과 초록 첫 상자의 마지막
이송은 검증한 높이의 직선 경로를 사용하며 관절 이동량을 각각 3.00 rad와
2.10 rad로 제한합니다. 모든 상자는 수직으로 들어 올리고 수직으로 내려놓습니다.

MoveIt은 이 조건에서 현재 관절 자세와 충돌 상태에 맞춰 궤적을 계산합니다.
운반과 측면 경유 궤적은 실행 전에 각 지점 사이의 손목 3번 관절 회전량을
절댓값으로 더합니다. 한 구간에서 합계가 1.00 rad를 넘으면 실행을 차단합니다.
차단하면 해당 구간과 계산된 회전량을 로그에 남기고 현재 흡착을 유지합니다.

충돌 검사, 궤적 실행 또는 수직 이동이 실패하면 벨트를 멈추고 다른 경유점이나 우회 경로를
자동으로 시도하지 않습니다. 기준 경유점, 운반 높이, 흡착 방향, 이송 방식
또는 상한을 바꾸려면 변경 이유와 예상 장점·단점을 성민에게 설명하고
명시적인 승인을 받습니다.

공용 월드에서 저장된 운반 궤적만 시험하려면 `fixed_transfer_dir:=/절대/경로`를
지정합니다. 이 폴더에는 승인된 `RobotTrajectory` CDR을
`<색>_l<층>_c<칸>.cdr`로 둡니다. 층과 칸은 0부터 시작합니다.
영상과 별도로 원본 관절 궤적이 저장된 공용 월드의 파랑 첫 칸이 현재 검증 대상입니다.
누락된 칸은 집기 전에 거부하고, 운반 시작 관절·도착 위치·현 장면의 기록된 관절점을
검사한 뒤 저장된 구간을 재생합니다. RGB 동기 집기와 수직 배치는 기존 계산을 사용합니다.

### 에이전트 v1과 Gazebo VLA 관찰

업무 화면에서 `빨간 상자 몇 개 있어?`, `파랑 팔레트 총무게`,
`파랑 전체 반출`, `반출 어디까지 됐어?`, `반출 취소해`를 입력할 수 있습니다.
규칙 파서의 정상 15개와 거절 15개는
`python3 src/sorting_vision/test/test_sorting_agent.py`로 검증합니다.
`SORTING_AGENT_MODEL`과 `ANTHROPIC_API_KEY`를 둘 다 설정하면 규칙이 처리하지 못한
조회 문장만 Claude에 전달합니다. 반출과 취소는 명시적인 명령과 업무 화면 확인을 거칩니다.
취소 후 팔레트 위치가 확인될 때까지 분류 관리자가 예약과 재고를 유지합니다.

Gazebo 흡착력 한도를 압력차와 컵의 유효 면적 합계로 지정하려면 통합 런치에
`suction_pressure_kpa:=60.0 suction_effective_area_cm2:=26.6666667`을 추가합니다.
약 160 N의 시험 설정이며 `suction_capacity_n` 직접 설정과 함께 사용하지 않습니다.
정적 계산은 로봇의 기존 흡착 명령 직전에 적용됩니다.

공용 월드와 동일한 ROS 도메인에서 관찰 데이터를 저장합니다.

```bash
ros2 run sorting_vision vla_observer.py capture experiments/agent_v1/capture --duration 180
```

별도 Python 환경에 OpenVLA 모델 카드에 명시된 추론 의존성을 설치하고, 검토한 로컬
체크포인트와 그 체크포인트에 포함된 정규화 키로 예측을 생성합니다.

```bash
python src/sorting_vision/scripts/vla_observer.py infer experiments/agent_v1/capture \
  --model /path/to/local/openvla-checkpoint --unnorm-key bridge_orig
```

`predictions.jsonl`에는 프레임, ROS 상자 ID, 관절 스냅샷, 모델의 7개 동작 값이 기록됩니다.
`bridge_orig`는 Bridge 데이터 좌표계 예시입니다. UR10e의 기준 경유점과 수치 비교에는
별도의 좌표 및 동작 보정이 필요합니다. 관찰 스크립트는 팔과 지게차에 명령을 발행하지 않습니다.

### 공용 Gazebo에서 손목 RGB와 불량 상자 통과 시험

`moving_mode:=off quality_gate:=true`를 사용하면 UR10e 그리퍼 측면에 시험용
RGB 센서가 추가됩니다. 고정 상단 카메라와 HSV가 추적 ID·좌표·각도를 공급하고,
상단 YOLO가 동일한 촬영 시각의 영상에서 해당 ID의 품질을 판정합니다. 손목 YOLO는
촬영 시각의 TF로 그 ID를 손목 영상에 투영해 별도의 관찰 결과를 발행합니다.
손목의 가림과 판정 시점을 평가하는 동안 픽 허용은 상단 YOLO 판정을 사용합니다.

시험 모드에서는 상단 카메라의 가로 시야를 넓혀 투입 위치와 정지 픽 위치를
함께 추적합니다. YOLO는 기존 640×480 중앙 영역에서 품질을 판정합니다.
같은 추적 ID에 대해 서로 다른 촬영 시각의 연속 세 판정이 일치해야
분류 관리자가 정상 또는 불량으로 확정합니다.

정상 상자는 승인된 RGB 추적 ID를 집기 위치까지 유지한 뒤, 벨트를 멈춰 기준 영상의 정지 픽을 실행합니다. 정지 위치에서 ID를 재확인하며, 다시 찾지 못하면 픽을 요청하지 않습니다. 불량이거나 판정 시간이 만료된
상자는 픽을 요청하지 않고 0.10m/s로 벨트 끝의 수거함으로 보냅니다.
분류 관리자는 Gazebo 모델 위치로 수거함 도착을 확인한 뒤 다음 상자를
투입합니다. 수거된 상자는 작업 처리 수량에 포함되고 팔레트 수량에는
포함되지 않습니다. 정상 픽 준비와 개별 상자 투입 사이에는 기존 정지 구간이
있습니다. 수거 위치 확인 실패, 운영자 일시 정지, 팔 또는 월드 상태 신호 누락은
벨트 정지 조건입니다.

같은 품질 검사를 이동 픽에 연결하려면 `moving_mode:=moving quality_gate:=true`로
실행합니다. 첫 투입 전 상단 RGB와 YOLO 준비 신호를 확인합니다. 상류에서 추적 ID를 확보하고, 품질 판정은 기존 검사 구간에서 확정합니다. 정상 ID는 벨트가 움직이는 동안 RGB 도착 예측에 맞춰 집습니다.
상류 픽 요청 구간이 끝날 때까지 정상 판정이 확인되지 않으면 재검 대상으로 보내고,
불량 판정 상자와 동일하게 수거함 도착을 확인합니다. 이 모드에서 정지 픽으로
자동 전환하지 않습니다.

각 터미널에서 ROS와 작업 공간을 소싱하고 같은 ROS 도메인 번호를 사용합니다.
YOLO Python 환경에는 Jazzy ROS 패키지와 작업 공간 인터페이스가 필요합니다.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=81
weights=experiments/d106/carton_defects/live_gate/adapted/weights/last.pt
```

```bash
# 터미널 1
ros2 launch sorting_vision integrated_factory.launch.py moving_mode:=off quality_gate:=true
# 터미널 2
.venv/bin/python src/sorting_vision/scripts/carton_quality.py --weights "$weights" --paired-frames
# 터미널 3
.venv/bin/python src/sorting_vision/scripts/carton_quality.py --weights "$weights" --camera wrist \
  --ros-args -r /tf:=/sorting/tf -r /tf_static:=/sorting/tf_static
```

손목 영상은 `/wrist_cam/image_raw`, 손목 관찰 결과는
`/vision/carton_quality_wrist`, 불량 통과와 수거 결과는
`/sort_manager/reject_event`에서 확인합니다. 카메라 형상은 시뮬레이션용이며
실물 브래킷의 충돌과 질량은 별도로 검증해야 합니다.
