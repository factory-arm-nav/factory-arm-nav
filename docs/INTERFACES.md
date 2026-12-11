# ROS 2 인터페이스 정의 (초안)

> 공동 소유. `src/factory_interfaces`에 그대로 옮긴다. 바꿀 때는 둘이 합의하고 DECISION.md에 기록.
> 1일차에 이 초안을 확정하고 빈 노드끼리 메시지가 오가는지부터 확인한다(목업 우선).
>
> ✅ 2026-12-01 `src/factory_interfaces` 패키지로 만들었다(아래 코드 블록에서 그대로 생성, Python·C++ 빌드 확인).
> 사용: `from factory_interfaces.msg import Inventory` / `#include "factory_interfaces/msg/inventory.hpp"`

## 1. 메시지 (`factory_interfaces/msg`)

```text
# BoxDetection.msg — 비전 → 분류 관리자
std_msgs/Header header          # frame_id = "world"
string color                    # BLUE | RED | GREEN | YELLOW | UNKNOWN
geometry_msgs/Point position    # 상자 윗면 중심 [m]
float32 yaw                     # 상자 긴 변(200 mm) 방향 [rad], 0 ~ π로 정규화 (집게 파지에 필수)
float32 confidence              # 0~1
int32 track_id                  # 객체 추적 ID (같은 상자는 같은 ID)
geometry_msgs/Vector3 velocity  # 상자 속도 [m/s] (벨트 방향 −y, 약 0.1)
builtin_interfaces/Time eta     # 추적 구간 진입 예상 시각
# header.stamp = 촬영 시각. 받는 쪽은 (현재 시각 − stamp) × velocity 만큼 위치를 보정

# Inventory.msg — 분류 관리자 → 모두 (변화 시 + 1 Hz)
std_msgs/Header header
uint32[4] counts                # [BLUE, RED, GREEN, YELLOW] 순서 고정
bool[4] reserved                # 반출 진행 중인 구역
bool[4] pallet_present          # 구역에 팔레트가 놓여 있는지 (새 팔레트 스폰 시 true)
uint32 outbound_free            # 출고장 남은 칸 수 (처음 4)
uint32 unsorted                 # 미분류(불량함으로 흘려보낸) 상자 수
uint32 conveyor_stops           # 폴백으로 컨베이어를 멈춘 횟수
string sort_state               # IDLE | RUNNING | STOPPED_FALLBACK | PAUSED | DONE
uint32 processed
uint32 target

# SafetyAlert.msg — 안전 모니터 → 관제 GUI, 업무 화면
std_msgs/Header header
uint8 LEVEL_INFO=0
uint8 LEVEL_CAUTION=1
uint8 LEVEL_DANGER=2
uint8 level
string type                     # PERSON_NEAR | PERSON_ON_PATH | PERSON_FALLEN | PERSON_UNAWARE | ESTOP | CAMERA_LOST | MONITOR_LOST
float32 distance                # [m], 모르면 -1
string message                  # 화면 표시용 한국어 문장

# Interlock.msg — 지게차 → 분류 관리자·관제 GUI (D-114, D-122)
# 토픽 /forklift/interlock, TRANSIENT_LOCAL. 바뀔 때 + 2 Hz
std_msgs/Header header
bool[4] blocked                 # [BLUE, RED, GREEN, YELLOW] true = 팔이 그 팔레트에 놓으면 안 됨
float32[4] gap                  # 지게차 외곽 ~ 그 팔레트 간격 [m], 모르면 -1
bool pose_ok                    # false = 지게차 위치를 몰라 전부 막음
string reason                   # 화면 표시용 한국어
```

**받는 쪽 규칙 (분류 관리자)**: 놓기 직전에 `blocked[색]`을 본다. true면 그 상자는 놓지 않고 기다리거나 불량함으로 보낸다.
마지막 메시지가 **2초 넘게 오래되면 전부 막힌 것**으로 본다. 한 번도 못 받았으면 지게차가 없는 실행으로 보고 막지 않는다.

## 2. 서비스 (`factory_interfaces/srv`)

```text
# StartSorting.srv — 업무 화면 → 분류 관리자
uint32 target_count             # 지정 수량 N
---
bool accepted
string message

# (std_srvs/Trigger 사용) /sort_manager/pause, /sort_manager/resume, /sort_manager/stop

# SpawnPallet.srv — 지게차 내부용: 반출 미션(FetchZone 서버) → 팔레트 스포너 (/forklift/spawn_pallet)
# 반출하는 팔레트가 구역을 벗어난 뒤 같은 자리에 빈 팔레트(다음 세대)를 만든다. D-107 규칙 2~4
string color                    # BLUE | YELLOW | RED | GREEN
---
bool success
string pallet_name              # 새로 만든 팔레트 이름 (예: pallet_blue_1). 실패 시 빈 문자열
string message                  # 실패 이유 (화면 표시용 한국어 문장)

# AskCamera.srv — 에이전트·사건 기록 → 지게차 VLM (/forklift/ask_camera, 제안서 docs/proposals/agent_role.md 9.2)
# 지게차 전방 카메라 최신 한 장 + 질문 → Claude → 한국어 답. 몇 초 걸리므로 안전 정지에는 쓰지 않음
string question                 # 한국어 질문
string context                  # 센서 사실 (예: "라이다 최근접 2.1 m"). 답의 숫자는 여기 값만 씀. 없으면 빈 문자열
---
bool success
string answer                   # 한국어 답 (2~3문장)
string error                    # 실패 이유 (카메라 없음, 인증 정보 없음, API 오류 등)
float32 latency                 # 질문 받고 답할 때까지 [s]
float32 image_age               # 답에 쓴 사진이 얼마나 오래됐는지 [s]
string image_path               # 로컬에 저장한 사진 경로 (~/.ros/factory_amr_nav/vlm/, 저장소 밖)

# AskAgent: 관제 GUI·터미널 → 지게차 에이전트 (D-124)
# 원본: docs/INTERFACES.md (바꿀 때 둘 다 고칠 것)
# 서비스 /forklift/agent/ask. 질문 → 에이전트가 도구(상태·카메라 VLM·사건·반출 기록·분류 상태)를 골라 쓰고 한국어로 답
# 에이전트는 지게차를 직접 움직이지 않는다. 반출이 필요하면 proposed_action으로 제안만 하고, 사람이 GUI에서 승인해야 실행
string question                 # 한국어 질문
---
bool success
string answer                   # 한국어 답
string error                    # 실패 이유 (질문 비어 있음 등). Claude가 실패해도 규칙 기반 답이 오면 success=true
float32 latency                 # 질문 받고 답할 때까지 [s]
string backend                  # claude | rules (Claude 실패·인증 없음이면 rules로 대신 답함)
string[] tools_used             # 쓴 도구 이름 (순서대로)
string proposed_action          # "" 또는 "FETCH:<BLUE|RED|GREEN|YELLOW>" — 사람 승인 뒤 관제 GUI가 실행
```

## 3. 액션 (`factory_interfaces/action`)

```text
# PickPlace.action — 분류 관리자 → 로봇팔
string color                    # UNKNOWN은 보내지 않음 (컨베이어 끝 불량함으로 흘려보냄)
int32 track_id
geometry_msgs/Point pick_position   # stamp 시점 위치
builtin_interfaces/Time stamp       # pick_position을 잰 시각
geometry_msgs/Vector3 belt_velocity # 이 속도로 위치를 앞으로 계산하고 같은 속도로 따라가며 집음
bool stop_and_pick                  # true = 폴백 (컨베이어 정지 상태에서 집기)
float32 pick_yaw                # 비전이 준 회전각 → 손목 회전
uint8 slot_index                # 팔레트 칸 번호 0~11 (1단 0~5, 2단 6~11, 분류 관리자가 지정)
---
bool success
string error                    # PLAN_FAILED | MISSED_WINDOW | GRASP_FAILED | SLIPPED | SLOT_FULL | TIMEOUT ...
---
string stage                    # WAIT_INTERCEPT | SYNC_DESCEND | CLOSE | LIFT | MOVE | PLACE | OPEN | RETURN

# FetchZone.action — 에이전트(업무 화면)·관제 GUI → 지게차
string color
---
bool success
uint32 delivered_count         # /inventory의 그 색 개수. 분류 관리자(/inventory) 연결 전에는 항상 0
string error                    # 실패 이유 (한국어). 팔레트를 든 뒤 실패하면 "… 이 자리에 내려놓음"이 덧붙음 (D-121)
---
string stage                    # TO_ZONE | ALIGN | LIFT | LEAVE_ZONE | TO_OUTBOUND | DROP | RETURN | PAUSED_SAFETY
float32 progress                # 0~1
```

## 4. 토픽·이름 목록

| 이름 | 타입 | 보내는 쪽 → 받는 쪽 |
|---|---|---|
| `/conveyor/cmd_vel` | `std_msgs/Float64` | 분류 관리자 → Gazebo 컨베이어 (ros_gz_bridge) |
| `/conveyor/speed` | `std_msgs/Float64` | 컨베이어 실제 속도 → 비전·로봇팔 (예측 보정용) |
| `/conveyor_cam/image_raw` | `sensor_msgs/Image` | Gazebo → 비전 |
| `/vision/detections` | `BoxDetection` | 비전 → 분류 관리자 (추적 ID별로 색 확정 시 1회 + 위치 갱신) |
| `/vision/debug_image` | `sensor_msgs/Image` | 비전 → 업무 화면 |
| `/inventory` | `Inventory` | 분류 관리자 → 업무 화면·에이전트·관제 GUI |
| `/arm/pick_place` | `PickPlace` (액션) | 분류 관리자 → 로봇팔 |
| `/forklift/fetch_zone` | `FetchZone` (액션) | 업무 화면(에이전트) → 지게차 |
| `/forklift/camera/image_raw` | `sensor_msgs/Image` | Gazebo → 안전 모니터 |
| `/safety/alert` | `SafetyAlert` | 안전 모니터 → GUI 2개 |
| `/forklift/interlock` | `Interlock` (TRANSIENT_LOCAL) | 지게차 인터록 노드 → 분류 관리자·관제 GUI. 바뀔 때 + 2 Hz (D-122) |
| `/forklift/ask_camera` | `AskCamera` (서비스) | 에이전트·사건 기록 → 지게차 VLM. 인증: `ANTHROPIC_API_KEY` 또는 `ant auth login` |
| `/events/incident` | `std_msgs/String` (JSON, TRANSIENT_LOCAL 최근 10개) | 사건 기록 → 에이전트. 지게차가 멈춘 사건 하나 = 앞 60초 + 풀릴 때까지의 단계·경보·인터록·위치 + VLM 장면 설명 |
| `/events/fetch_log` | `std_msgs/String` (JSON, TRANSIENT_LOCAL 최근 20개) | 사건 기록 → 에이전트. 반출 하나가 끝날 때마다 결과·시간·단계별 시각 |
| `/forklift/agent/ask` | `AskAgent` (서비스) | 관제 GUI 에이전트 탭·터미널 → 지게차 에이전트 (D-124). 반출은 `proposed_action`으로 제안만, 사람이 승인해야 실행 |
| `/forklift/agent/report` | `std_msgs/String` (JSON, TRANSIENT_LOCAL 최근 10개) | 지게차 에이전트 → 관제 GUI·팔 에이전트. 새 사건마다 보고서 `{incident_id, time, backend, latency_s, tools_used, report}` |
| `/safety/pose_image` | `sensor_msgs/Image` | 안전 모니터 → 관제 GUI |
| `/safety/horn` | `std_msgs/Empty` | 안전 모니터 → Gazebo 걷는 사람 플러그인. 지게차를 못 보는 사람에게 경적, 3초에 한 번까지 (Gazebo 이름 `/people/horn`, D-126) |
| `/people/poses` | `geometry_msgs/PoseArray` | Gazebo 걷는 사람 플러그인 → 관제 GUI·측정 스크립트. 10 Hz, 실제 위치 (`with_person:=true`일 때만, D-125) |
| `/people/set` (Gazebo 토픽) | `gz.msgs.Pose_V` | 학습 사진 수집 → Gazebo. 이름 `작업자\|동작\|시각`으로 사람을 원하는 자세·위치에 세움. 평소에는 안 씀 (D-126) |
| `/people/event` | `std_msgs/String` | Gazebo 걷는 사람 플러그인 → 관제 GUI. 멈춤·비켜섬·돌발 글 |
| `/people/surprise` | `std_msgs/Empty` | 관제 GUI [돌발 보행자] → Gazebo. 60초 안에 달리는 지게차 앞으로 한 명이 뛰어듦 |
| `/forklift/spawn_pallet` | `SpawnPallet` (서비스) | 반출 미션 → 팔레트 스포너 (지게차 내부) |
| `/forklift/pallet/<이름>/attach`, `/detach` | `std_msgs/Empty` | 반출 미션·스포너 → Gazebo 포크–팔레트 붙이기 (`<이름>` = `pallet_<색>_<세대>`) |
| `/forklift/pallet/<이름>/state` | `std_msgs/String` | Gazebo → 지게차 (`attached` / `detached`, 바뀔 때만 발행) |
| `/world/factory/create` | `ros_gz_interfaces/SpawnEntity` (서비스) | 팔레트 스포너 → Gazebo (ros_gz_bridge) |
| `/e_stop` | `std_msgs/Bool` (TRANSIENT_LOCAL) | 관제 GUI → twist_mux 잠금·cmd_vel_gate·반출 미션·안전 모니터 (D-119) |
| `/safety/stop` | `std_msgs/Bool` (TRANSIENT_LOCAL) | 안전 모니터 → cmd_vel_gate(0 보냄)·반출 미션(일시 정지) |
| `/safety/heartbeat` | `std_msgs/Bool` | 안전 모니터 → cmd_vel_gate. 5 Hz, 1초 끊기면 관문이 정지 (D-121) |
| `/cmd_vel_gate/blocked` | `std_msgs/Bool` (TRANSIENT_LOCAL) | cmd_vel_gate → 반출 미션(일시 정지). 비상정지·안전 정지·안전 모니터 신호 끊김 중 하나라도 |
| `/speed_limit` | `nav2_msgs/SpeedLimit` | 안전 모니터 → Nav2 controller (사람 4 m 안 30 %, 0 = 제한 없음) |
| `cmd_vel_drive` / `cmd_vel_mission` / `cmd_vel_mux` | `geometry_msgs/Twist` | Nav2(collision_monitor) / 반출 미션 → twist_mux → cmd_vel_gate (지게차 내부) |
| `/cmd_vel` | `geometry_msgs/Twist` | cmd_vel_gate → Gazebo (지게차는 이 노드만 보냄) |
| `/gripper/command` | `control_msgs/GripperCommand` (액션) | 로봇팔 노드 → 그리퍼 컨트롤러 |
| `/sorting/zone_poses` | 파라미터(YAML) | 색별 팔레트 위치·칸 12개 좌표 — 팔(플레이스)과 지게차(접근점)가 같은 파일 사용 |

## 5. 재고가 바뀌는 시점

| 사건 | 재고 변화 | 누가 반영 |
|---|---|---|
| `PickPlace` 성공 | 해당 색 +1 | 분류 관리자 |
| `FetchZone` 수락 | 해당 색 `reserved = true` (그 색은 팔이 놓지 않음) | 분류 관리자가 액션 상태 구독 |
| 피드백 `LIFT` 완료 | 해당 색 0, `pallet_present = false` | 분류 관리자 |
| 피드백 `LEAVE_ZONE` 완료 (지게차가 구역을 벗어남) | **지게차 쪽이** 같은 자리에 빈 팔레트를 스폰한 뒤 이 피드백을 보냄 → 분류 관리자가 `pallet_present = true`, `reserved = false` → 그 색 분류 재개 | 지게차(스폰) / 분류 관리자(재고) |
| 피드백 `DROP` 완료 | `outbound_free − 1` | 분류 관리자 |
| `FetchZone` 성공 | 위 단계가 모두 끝난 상태 | — |
| `FetchZone` 실패·취소 | `reserved = false`, 수량 유지 | 분류 관리자 |
