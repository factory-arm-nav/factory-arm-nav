# factory_amr_nav — 비전 분류 로봇팔 + 자율주행 지게차 공장 물류 시뮬레이션

> 컨베이어로 들어온 **4색 상자(파랑·빨강·초록·노랑)** 를 비전으로 인식해 로봇팔이 색별 구역에 분류하고,
> 작업자가 "파란상자 전체 가져와줘"라고 말하면 **자율주행 지게차**가 해당 구역의 팔레트를 출고장으로 옮기는
> 2인 · 3주 프로젝트입니다. 전부 **ROS 2 Jazzy + Gazebo Harmonic + Nav2** 위에서 동작합니다.

## 1. 한눈에 보기

```
 [상자 투입] → 컨베이어(계속 흐름) → 상단 카메라 ─ 비전 노드(인식+추적) ─┐
                                                              ▼
 작업자 ── 업무 화면(주문·현황·채팅) ── 에이전트 ──► 분류 관리자 ──► 로봇팔(UR10e + 4컵 진공 그리퍼) ──► 색별 팔레트 4개
                                         │                                                  │
                                         └──── "파랑 전체 반출" ────► 지게차(Nav2) ◄────────┘
                                                                        │  전방 카메라 + 라이다
                                                                        ▼
                                                     자세추정 위험 감지 → 감속/정지/경보 → 관제 GUI
```

| 하위 시스템 | 하는 일 | 담당 (분류 로봇 = 성민 / 자율주행 지게차 = 지게차 담당) |
|---|---|---|
| 비전 | 컨베이어 위 상자 색 4종 인식 + 월드 좌표·회전각 산출 + **객체 추적**(ID·속도·도착 시점 예측) | 성민 |
| 분류 관리자 | 지정 수량 분류 시퀀스, 색별 재고 집계 | 성민 |
| 업무 화면 + 에이전트 | 작업자가 주문·현황 확인, 자연어로 반출 지시 | 성민 |
| 로봇팔 | 움직이는 상자를 **추적 픽**(벨트 속도에 맞춰 따라가며 상자 윗면을 진공 흡착) → 색별 팔레트의 빈 칸에 플레이스 | 성민 |
| 지게차 | Nav2 자율주행, 팔레트 들기·내리기, 출고장 이동, 빈 팔레트 스폰 | 지게차 담당 |
| 안전 | 사람 자세추정 → 위험도 판단 → 감속·정지·경보 | 지게차 담당 |
| 전체 관제 GUI | 공장 전체(분류 셀 상태·재고, 지게차 위치·미션, 카메라, 경보 이력, 비상정지) 표시 | 지게차 담당 |

역할·주차별 계획: [ROLES.md](ROLES.md) · 기술 결정과 근거: [DECISION.md](DECISION.md) ·
ROS 인터페이스: [docs/INTERFACES.md](docs/INTERFACES.md) · 비전 모델 비교 계획: [docs/MODEL_COMPARISON.md](docs/MODEL_COMPARISON.md)

## 2. 데모 시나리오 (최종 발표 기준)

1. 작업자가 업무 화면에서 **분류 수량 `N = 12`** 를 입력하고 [분류 시작]을 누른다.
2. 컨베이어에 무작위 색 상자가 일정 간격으로 투입되고, 컨베이어는 **멈추지 않고** 계속 흐른다.
3. 비전이 다가오는 상자의 색·좌표·회전각을 인식하고 추적 ID를 붙여, 추적 구간에 들어올 시점을 예측한다.
   로봇팔이 벨트 속도에 맞춰 따라가며 상자를 집어 같은 색 팔레트에 놓는다. 인식 실패 상자는 컨베이어 끝 불량함으로 흘러간다.
4. 12개가 끝나면 업무 화면에 색별 수량이 표시된다. 예: 파랑 4 · 빨강 3 · 초록 2 · 노랑 3.
5. 작업자가 채팅창에 **"파란상자 전체 가져와줘"** 를 입력한다.
6. 에이전트가 "파랑 팔레트(4개)를 출고장으로 옮길까요?"라고 확인을 받은 뒤 지게차에 반출을 지시한다.
7. 지게차가 파랑 구역으로 가서 팔레트를 들고 출고장으로 이동한다.
8. 이동 중 통로에 사람이 나타나면 관제 GUI에 경보가 뜨고 지게차가 감속·정지한다. 사람이 비키면 다시 출발한다.
9. 출고장에 팔레트를 내려놓고 대기 위치로 복귀한다. 재고에서 파랑이 0이 된다.
10. 비워진 파랑 구역에는 작업자가 빈 팔레트를 채워 넣는다. 시뮬레이션에서는 지게차가 팔레트를 들고 구역을 벗어나는 순간 **빈 팔레트가 자동으로 새로 스폰**되고, 파랑 분류가 다시 가능해진다.

## 3. 분류 (비전 + 로봇팔) 상세

### 3.1 작업 셀 구성

UR10e 선정과 작업 셀 규격의 근거는 [DECISION.md](DECISION.md)의 D-104와 D-113에 정리되어 있습니다. 그리퍼는 아래 4컵 진공 흡착식으로 변경했습니다.

| 요소 | 규격 |
|---|---|
| 상자 | 골판지 카톤 **200 × 130 × 120 mm** (ISO 3394 모듈 600×400의 1/3 × 1/3 기준, 외치수), 무게 **1.0 kg**, 4색 단색 |
| 컨베이어 | 벨트 폭 400 mm(프레임 폭 500 mm), **길이 4.0 m**, 작업 높이 **800 mm**. 로봇 앞을 옆으로 지나가는 **측면 통과형**(로봇에서 0.85 m). 속도 0.1 m/s로 시작 → 목표 0.2 m/s. 가이드 레일 간격 150 mm로 상자 긴 변을 벨트 방향으로 정렬. Gazebo `TrackController`로 구동 |
| 상단 카메라 | 추적 구간보다 상류(y = +0.9 m), 벨트 위 1.0 m에 수직 하향 고정 → 약 1.1 m 구간을 봄. 팔이 가리지 않는 위치에서 인식·추적을 끝내고 도착을 예측. 640×480, 10 Hz |
| 로봇팔 | **UR10e** (작업 반경 1300 mm, 가반하중 12.5 kg) + MoveIt2, 높이 500 mm 받침대 위 설치 (D-104) |
| 그리퍼 | **4컵 진공 흡착식 그리퍼**. 지름 30 mm 컵 4개를 중심 간격 120 × 70 mm의 직사각형 네 모서리에 배치합니다. 컵 바깥쪽까지 포함한 크기는 150 × 100 mm입니다. |
| 흡착면과 TCP | 컵 배열의 긴 방향을 상자 윗면의 200 mm 긴 변에 맞춥니다. 컵 접촉면의 중심인 `gripper_tcp`는 `tool0`에서 도구 +Z 방향으로 70 mm 떨어져 있습니다. |
| 팔레트 | **ISO 3394 모듈 쿼터 팔레트 600 × 400 × 150 mm**, 색별 1개씩 총 4개 (D-113) |
| 추적 구간 | 로봇 정면 컨베이어 위 y = +0.35 → −0.35 m (길이 0.7 m). 이 구간 안에서만 집음 |
| 불량함 | 컨베이어 끝(y = −1.6 m)의 토트. `UNKNOWN` 상자는 팔이 건드리지 않고 그대로 흘려보냄 |
| 적재 | 팔레트 1장에 1단 2 × 3 = 6개, 2단까지 **최대 12개**. 상자 긴 변(200)을 팔레트 긴 변 방향으로 3개 붙여 놓고, 짧은 변 방향(130 mm)으로는 줄 사이에 40 mm 간격을 둠 |
| 배치 | 아래 3.2 그림. 로봇이 가운데, 앞에 컨베이어, 좌·우에 팔레트 1장씩, 뒤에 2장. 모든 칸이 팔 반경의 73 % 이내 |

분류 전용 벤치에서 UR10e와 4컵 진공 그리퍼를 띄우고, MoveIt으로 4색 상자의 정지 픽과 팔레트 배치를 실행할 수 있습니다. 실행 및 검증 방법은 [분류 패키지 README](src/sorting_vision/README.md)에 있습니다.

### 3.2 배치 (위에서 본 그림, D-114)

```
                  [ 왼쪽 지게차 통로 ]                 ▲ 상자 투입 (y = +2.5)
                     ↓ P1 진입 (x = 0)                 ║
  y=+0.95 ─        ┌────────┐                          ║   📷 카메라 (y = +0.9)
                   │P1 파랑 │ 400 × 600                ║
  y=+0.35 ─        └────────┘                     ┌────╨────┐ y=+0.35
 [뒤쪽     ┌──────────┐                           │ 추적    │
  지게차 → │ P2 빨강  │ 600 × 400      ● UR10e    │ 구간    │  ↓ 상자 흐름
  통로]    ├──────────┤               (원점)      │ 0.7 m   │
         → │ P3 초록  │                           └────╥────┘ y=-0.35
           └──────────┘                                ║
  y=-0.35 ─        ┌────────┐                          ║  컨베이어 중심 x = 0.85
                   │P4 노랑 │                          ║  (프레임 0.60 ~ 1.10)
  y=-0.95 ─        └────────┘                          ▼
                     ↑ P4 진입 (x = 0)               [불량함] (y = -1.6)
                  [ 오른쪽 지게차 통로 ]
         x=-0.95 ~ -0.35       x=±0.2
```

| 거리 (UR10e 어깨 기준 3D, 반경 1.3 m 대비) | 값 |
|---|---|
| 추적 픽 구간 중앙 / 끝(±0.35 m) | 0.93 m (72 %) / 0.99 m (76 %) |
| 좌·우 팔레트 칸 중 가장 먼 곳 | 0.90 m (69 %) |
| 뒤 팔레트 칸 중 가장 먼 곳 | 0.94 m (73 %) |
| 팔레트 모서리 중 가장 먼 곳 | 1.07 m (83 %) |
| 가장 가까운 칸 (수평) | 0.35 m — 베이스 바로 위 영역(약 0.3 m 이내)은 피함 |
| 지게차 좌·우 진입로와 컨베이어 프레임 간격 | 0.30 m |

### 3.3 분류 시퀀스 (지정 수량, 추적 픽)

```
 IDLE ─[분류 시작(N)]→ RUNNING: 컨베이어 계속 구동, 스포너가 간격 1.0 m로 N개 투입
                         │
   비전: 카메라 구간에서 인식·추적 → 색·회전각 확정 (여러 프레임 투표) → 추적 구간 도착 시각 예측
                         │
   분류 관리자: 색별 칸 배정 → 로봇팔에 PickPlace(추적 ID, 예측 위치, 벨트 속도)
                         │
   로봇팔: 교차 지점 위로 이동 → 벨트 속도에 맞춰 같이 움직이며 하강 → 진공 흡착 → 들기 → 팔레트 칸에 내려놓고 흡착 해제
                         │
   처리 수 = N → DONE (컨베이어 정지)
```

| 상황 | 처리 |
|---|---|
| `UNKNOWN` (인식 실패) | 집지 않음 → 컨베이어 끝 불량함으로 흘러감, '미분류' 집계 |
| 팔이 아직 이전 상자 작업 중이거나, 상자가 구간 끝(y = −0.35)에 닿을 때까지 못 잡음 | **컨베이어를 멈추고 정지 상태에서 픽** (같은 배치 그대로 쓰는 폴백) → 놓은 뒤 재개 |
| 파지 실패 (흡착에 실패하거나 들어 올리는 중 상자가 떨어짐) | 컨베이어 정지 → 정지 픽으로 1회 재시도 → 실패 시 '미분류'로 손으로 치우는 것으로 처리 |
| 팔레트 가득 참 | 그 색 상자가 오면 컨베이어 정지 + 업무 화면 알림 |
| 해당 색 반출 진행 중 (새 팔레트 스폰 전) | 그 색 상자가 구간에 오면 컨베이어 정지, 스폰 후 재개 |

- 컨베이어는 기본적으로 멈추지 않습니다. 멈추는 건 위 표의 예외 상황뿐이고, 멈춘 횟수도 KPI로 기록합니다.
- 색별 재고는 **분류 관리자 한 곳에서만** 관리합니다. 업무 화면·에이전트·관제 GUI는 모두 이 값을 구독합니다.
- 확장(여유 있을 때): 벨트 0.2 m/s, 색별 목표 수량.

### 3.4 비전 출력

| 항목 | 내용 |
|---|---|
| 색 | `BLUE` / `RED` / `GREEN` / `YELLOW` / `UNKNOWN` |
| 좌표 | 상자 윗면 중심의 `world` 좌표 (x, y, z) [m]. 카메라 내부 파라미터 + 컨베이어 평면 높이로 픽셀 → 월드 변환 |
| 회전각 | 상자 긴 변(200 mm)의 방향 yaw [rad]. 컵 네 개가 윗면 안에 들어오도록 2×2 배열의 긴 방향을 상자의 긴 변과 맞춤. 직사각형이라 0~180°로 정규화하고, θ와 θ+180° 중 현재 손목 각도에 가까운 쪽을 선택 |
| 신뢰도 | 0~1. 여러 프레임 판정을 모아(다수결) 임계값 미만이면 `UNKNOWN` |
| 추적 | 추적 ID(같은 상자 = 같은 ID), 속도 벡터 [m/s], 촬영 시각(stamp). 로봇팔은 `stamp` 이후 경과 시간 × 속도로 현재 위치를 계산 |
| 모델 | **아직 미정** — HSV 규칙 / YOLO-OBB 4클래스 / YOLO 1클래스 + HSV 색·각도 판정을 같은 기준으로 비교 후 1주차 금요일에 결정 ([MODEL_COMPARISON.md](docs/MODEL_COMPARISON.md)) |

## 4. 지게차 + 안전 상세

| 항목 | 내용 |
|---|---|
| 차체 | 자체 제작 차동구동 모델 (`forklift_description`). 외형은 레이맨 라이노세로스 RBOT30F 참고, 크기는 쿼터 팔레트용으로 축소 (D-115). 포크는 실제로 올라가는 직선 관절(0 ~ 150 mm) |
| 센서 | 2D 라이다(차체 앞 아래 0.15 m, 전방 270°), 전방 RGB 카메라(마스트 위, 자세추정용) |
| 지도 | `slam_toolbox`로 창고 구역을 한 번 매핑해 `maps/warehouse.yaml` 저장 → 이후 AMCL로 위치 추정 |
| 경로 계획 / 추종 | Nav2 기본 플러그인: 전역 NavFn, 지역 Regulated Pure Pursuit (CPU 부담이 적음, D-107) |
| 차체 규격 | 쿼터 팔레트(600×400)용 소형 AMR 지게차급: 차체 약 1.0 × 0.6 m, 포크 길이 600 mm(팔레트 400 면으로 진입), 포크 간격 210 mm(포켓 가운데), 최대속도 1.0 m/s(모델 한계), Nav2 주행 1.0 m/s(적재 포함, D-117) |
| 진입 경로 | 좌 P1은 왼쪽 통로에서, 우 P4는 오른쪽 통로에서 y 방향으로 직진 / 뒤 P2·P3는 뒤쪽 통로에서 x 방향으로 직진 |
| 반출 미션 | `/forklift/fetch_zone` (`forklift_mission/fetch_zone_server`): 진입 직전까지 Nav2 → 옆 어긋남 보정(비스듬히 후진) → 직진해 포크를 포켓에 넣음 → 붙이기 + 포크 60 mm(팔레트도 6 cm 뜸) → 후진해 구역 벗어남 → 빈 팔레트 스폰 → 출고장 빈 칸 → 내려놓기 → 대기점. 4색 모두 성공 (120 ~ 163초, D-116) |
| 반출 미션 | `FetchZone(color)` 액션: 구역 이동 → 들기 → 출고장 이동 → 내리기 → 대기점 복귀 |
| 인터록 | `/forklift/interlock` (`forklift_mission/interlock`): 지게차가 팔레트 1.0 m 안이면 그 통로(좌 파랑 / 우 노랑 / 뒤 빨강·초록)에 팔이 놓지 않게 알림, 1.5 m 밖에서 풂. 위치를 모르면 전부 막음. 관제 GUI 지도에 '팔 금지' (D-114, D-122) |
| 지게차 VLM | `/forklift/ask_camera` (`forklift_mission/vlm_camera`): 전방 카메라 한 장 + 질문 → Claude → 한국어 답. 숫자는 센서 값만, 안전 정지에는 안 씀 (D-123) |
| 지게차 에이전트 | `/forklift/agent/ask` (`forklift_mission/forklift_agent`) + 관제 GUI '에이전트' 탭: 질문 → Claude 도구 호출(상태·카메라·사건·반출 기록·분류 상태) → 답. 반출은 제안만, 사람이 승인. 사건마다 보고서. Claude를 못 쓰면 규칙 기반 (D-124, 정리 [docs/FORKLIFT_AGENT.md](docs/FORKLIFT_AGENT.md)) |
| 사건 기록 | `forklift_mission/event_recorder`: 지게차가 멈춘 사건을 앞 60초 기록 + VLM 장면 설명과 묶어 `/events/incident`, 반출마다 `/events/fetch_log` (D-123) |
| 빈 팔레트 | 작업자가 채워 넣는 것으로 가정. 시뮬레이션에서는 지게차가 팔레트를 들고 구역을 벗어나면 스포너가 같은 자리에 빈 팔레트를 새로 생성 |
| 출고장 | 4칸. 내려놓은 팔레트는 데모 동안 그대로 둠 (칸이 다 차면 에이전트가 반출 전에 알림) |
| 물리적 정지 | Nav2 `collision_monitor`: 라이다(자기 몸·실은 팔레트를 지운 `/scan_filtered`)로 외곽이 **1.2초 안에 닿을 것 같으면** 그만큼 감속·정지 (FootprintApproach) |
| 사람 위험 감지 | 전방 카메라 → 자세추정(YOLO pose, nano급) → 사람 거리·작업 구역 침범·쓰러짐 판단 → 경보 + 감속/정지 요청 |
| 비상정지 | `twist_mux`의 lock 입력 + 마지막 관문 `cmd_vel_gate`가 0을 20 Hz로 보냄. 관제 GUI의 [비상정지] 버튼이 어떤 지령보다 우선 (D-119) |
| 센서 고장 | 안전 모니터 신호(`/safety/heartbeat`)가 1초 끊기거나 카메라 영상이 끊기면 정지 — "센서가 없으면 멈춤" (D-121) |

위험도 규칙 (2주차 시험으로 정한 값, D-119. 거리는 라이다 기준):

| 등급 | 조건 | 동작 |
|---|---|---|
| 주의 | 사람 감지, 거리 4 m 이내 | 관제 GUI 노란 경보, Nav2 최고 속도 30 % |
| 위험 | 지게차 경로 위(폭 ±0.8 m) 2.0 m 이내, 또는 어디든 1.2 m 이내, 또는 횡단보도를 건널 사람 | 빨간 경보, 정지. 조건이 1초 동안 없으면 재출발 |
| 쓰러짐 | 어깨–엉덩이 선이 세로에서 60° 넘게 기움 (또는 사람 상자가 가로로 김) | 빨간 경보, 4 m 안이면 정지 (시뮬레이션 사람은 걷기만 해서 아직 시험 못 함) |

## 5. 에이전트 사용 규칙

반출은 **색 구역(팔레트) 단위**입니다. 분류가 끝나면 상자는 색별로 한 팔레트에 모여 있으므로 지게차는
팔레트 하나를 통째로 옮깁니다. 따라서 **한 번에 한 색, 그 색 전체**만 반출할 수 있습니다.

| 입력 예 | 처리 |
|---|---|
| "파란상자 전체 가져와줘" / "파랑 다 출고해" | ✅ 확인 질문 → 승인 시 파랑 팔레트 반출 |
| "지금 빨강 몇 개 있어?" | ✅ 재고 조회 후 답변 |
| "지게차 어디야?" / "반출 취소해" | ✅ 상태 조회 / 진행 중 작업 취소 |
| "파란상자 3개 가져와줘" | ❌ 수량 지정 불가 → "팔레트 단위라 파랑 전체(4개)만 가능합니다. 전체 반출할까요?" |
| "파랑 3개, 노랑 3개 가져와줘" | ❌ 여러 색·수량 동시 불가 → 위와 같이 안내, 한 색씩 순서대로 진행할지 묻기 |
| 재고 0인 색 요청 | ❌ "초록은 현재 0개입니다" |
| 지게차가 작업 중일 때 새 요청 | ❌ 진행 중 작업과 남은 단계 안내, 완료 후 다시 요청하도록 안내 |

- 실제 로봇을 움직이는 요청은 **반드시 작업자 확인 후** 실행합니다.
- LLM 호출이 실패해도 데모가 멈추지 않도록 **규칙 기반 파서**를 예비로 둡니다 (D-110).

## 6. 폴더 구조 (colcon 워크스페이스)

```
factory-arm-nav/                 ← 이 폴더가 colcon 워크스페이스 루트
├── README.md / DECISION.md / ROLES.md
├── docs/
│   ├── INTERFACES.md            # 토픽·서비스·액션 정의 (공동 소유, 변경 시 합의)
│   ├── MODEL_COMPARISON.md      # 비전 모델 비교 계획·결과
│   └── weekly/                  # 주간 회고
├── src/
│   ├── factory_interfaces/      # 공동  msg / srv / action (ament_cmake)
│   ├── factory_gazebo/          # 공동  world, 모델(컨베이어·상자·팔레트·사람), 스포너
│   ├── factory_bringup/         # 공동  전체·부분 실행 launch (분류 쪽 패키지 자동 포함)
│   ├── sorting_vision/          # 성민 비전 노드, 좌표 변환
│   ├── sort_manager/            # 성민 지정 수량 시퀀스, 재고
│   ├── worker_ui/               # 성민 업무 화면(PySide6) + 에이전트
│   ├── sorting_arm/             # 성민 UR10e + 4컵 진공 그리퍼 + MoveIt2 픽앤플레이스 (패키지 분리 계획)
│   ├── forklift_description/    # 지게차 지게차 URDF/xacro
│   ├── forklift_navigation/     # 지게차 Nav2 설정, 지도, 시뮬레이션 실행 파일
│   ├── forklift_mission/        # 지게차 빈 팔레트 스포너, (2주차) FetchZone 액션 서버
│   ├── safety_monitor/          # 지게차 자세추정 위험 감지, collision_monitor·twist_mux 설정
│   └── control_gui/             # 지게차 관제 GUI(PySide6)
├── tools/model_comparison/      # 성민 데이터 수집·라벨링·학습·평가 스크립트 (colcon 빌드 대상 아님)
├── maps/                        # slam_toolbox로 만든 지도
└── experiments/                 # KPI 측정 결과, 로그, 그래프
```

## 7. 평가 지표 (KPI)

| 영역 | 지표 | 목표 | 측정 (2026-12-10) |
|---|---|---|---|
| 비전 | 색 분류 정확도 (테스트셋) | ≥ 98 % |  |
| 비전 | 좌표 오차 (Gazebo 실제 위치 대비) | ≤ 10 mm |  |
| 비전 | 회전각 오차 | ≤ 5° |  |
| 분류 | 추적 픽 성공률 (0.1 m/s, 컨베이어 정지 없이 첫 시도) | ≥ 85 % |  |
| 분류 | 컨베이어 정지 폴백 발생 비율 | 측정·보고 (낮을수록 좋음) |  |
| 비전 | 추적 ID 끊김(ID switch) / 도착 위치 예측 오차 | 0 회 / ≤ 10 mm |  |
| 분류 | 운반 중 상자 낙하·미끄러짐(> 10 mm) | 0 회 / 20개 |  |
| 비전 | 추론 속도 (CPU, 640×480) / 촬영→명령 지연 | ≥ 10 FPS / ≤ 100 ms |  |
| 분류 | N = 20 시퀀스에서 상자당 분류 성공률 | ≥ 95 % |  |
| 분류 | 상자 1개 사이클 타임 | 측정·보고 |  |
| 지게차 | 반출 미션 성공률 (10회) | ≥ 90 % | **10/10 = 100 %** |
| 지게차 | 팔레트 앞 도착 오차 | ≤ 10 cm / 5° | 0.05 cm / 0.05° 미만 (포크 정렬 뒤) |
| 안전 | 사람 출현 → 정지까지 반응 시간 | ≤ 1.0 s | 첫 대응 최대 0.69 s, 정지 0.52 ~ 1.22 s (2 m 안, 4회 중 1회 넘음) |
| 안전 | 위험 시나리오 10회 중 충돌 | 0 회 | **0/10** (최소 간격 0.47 m) |
| 에이전트 | 테스트 문장 30개 의도 해석 정확도 | ≥ 95 % | 지게차 에이전트 30/30, 새 문장 12/12 |
| 에이전트 | 불가 요청(수량·여러 색) 올바른 거절 | 100 % | 지게차 에이전트 15/15, 새 문장 6/6 |

## 8. 개발 환경

| 항목 | 값 |
|---|---|
| OS | Ubuntu 24.04 (WSL2) |
| ROS 2 | Jazzy (설치됨) |
| 시뮬레이터 | Gazebo Harmonic (gz-sim 8, ROS 벤더 패키지로 설치됨) |
| PC 사양 | i5-12400, 내장 그래픽 UHD 730, WSL 메모리 10 GB — **GPU 가속 없이 CPU 렌더링(llvmpipe)** |

CPU 렌더링이라 Gazebo 창·카메라·라이다를 다 켜면 느립니다. 성능 규칙은 [DECISION.md](DECISION.md) D-111.

GUI는 PySide6가 가상환경에만 있어서 `ros2 run --prefix python3 ...`로 실행합니다
(colcon이 시스템 Python으로 실행 파일을 만들기 때문에 `--prefix` 없이 실행하면 PySide6를 못 찾음).

```bash
# 1) 추가 패키지 (1일차에 한 번)
sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-nav2-minimal-tb3-sim ros-jazzy-turtlebot3-teleop \
  ros-jazzy-slam-toolbox ros-jazzy-nav2-collision-monitor \
  ros-jazzy-twist-mux ros-jazzy-turtlebot3-gazebo ros-jazzy-ur-simulation-gz ros-jazzy-ur-moveit-config \
  ros-jazzy-ros2-controllers

# 2) Python 가상환경 (처음 한 번): 시스템 ROS 패키지를 보면서 YOLO·PySide6만 추가
cd ~/study/factory-arm-nav        # git clone https://github.com/factory-arm-nav/factory-arm-nav.git 한 폴더
python3 -m venv --system-site-packages .venv
touch .venv/COLCON_IGNORE          # colcon이 .venv 안을 패키지로 착각하지 않게
source .venv/bin/activate && pip install -r requirements.txt

# 2-1) WSL에서 GUI 한글이 네모(□)로 나오면: Ubuntu에 한글 폰트가 없는 것 → Windows 폰트를 내 계정에 연결 (sudo 불필요)
mkdir -p ~/.local/share/fonts/windows
for f in malgun.ttf malgunbd.ttf NanumSquareR.ttf gulim.ttc; do ln -sf /mnt/c/Windows/Fonts/$f ~/.local/share/fonts/windows/; done
fc-cache -f ~/.local/share/fonts      # 확인: fc-list :lang=ko

# 3) 빌드
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install && source install/setup.bash

# 4) 지게차 쪽 실행 (지금 동작하는 것)
ros2 launch forklift_navigation sim_nav.launch.py                 # 공장 world + 지게차(TurtleBot3 대역) + Nav2
ros2 launch forklift_navigation sim_nav.launch.py with_person:=true   # 사람 3명 포함
source .venv/bin/activate
ros2 run --prefix python3 control_gui control_gui                  # 전체 관제 GUI: 시뮬레이션 켜기·끄기, 목적지 보내기까지 이 창에서
python3 src/forklift_navigation/scripts/drive_check.py             # 7개 지점 주행 확인
ros2 service call /forklift/spawn_pallet factory_interfaces/srv/SpawnPallet "{color: RED}"   # 빈 팔레트 스폰 (sim_nav가 스포너도 띄움)

# 5) 전체 실행 (factory_bringup). GUI를 띄우려면 가상환경을 켠 셸에서
source .venv/bin/activate
ros2 launch factory_bringup sim.launch.py                # 전체: world + 분류 셀 + 지게차 + 관제 GUI·업무 화면
ros2 launch factory_bringup sim.launch.py gui:=false with_person:=true   # GUI 없이, 사람 3명 포함
ros2 launch factory_bringup sorting_only.launch.py       # 성민 개발용: world + 분류 셀 노드만
ros2 launch factory_bringup forklift_only.launch.py      # 지게차 담당 개발용: world + 지게차 + Nav2만
# 분류 쪽 패키지는 launch/<패키지 이름>.launch.py가 있으면 자동 포함 (없으면 "건너뜀" 표시)
# 규칙: src/factory_bringup/launch/parts.py 맨 위. world·/clock·/world/factory/create 브리지는 factory_gazebo/world.launch.py가 띄움
```

## 9. 협업 규칙

- 각자 `main`에 바로 커밋·푸시 (PR 없음, 2026-12-02 합의). `main`은 항상 빌드·실행되는 상태로 유지
- 푸시 전에 `git pull --rebase`로 상대 커밋을 먼저 받고, 빌드가 되는지 확인
- 공동 파일(`factory_interfaces`, `zone_poses.yaml`, `factory_gazebo`, `factory_bringup`)을 바꿨으면 커밋 메시지에 적고 상대에게 알림
- `factory_interfaces`와 `docs/INTERFACES.md` 변경은 둘이 합의하고 DECISION.md에 기록.
- 매주 금요일 오후: 통합 데모 + `docs/weekly/weekN.md` 회고.
- 3주차 수요일 = **기능 동결**. 이후로는 버그 수정·측정·발표 준비만.

## 10. 참고 자료

- Nav2 공식 문서 — Gazebo 설정 가이드, collision_monitor, Regulated Pure Pursuit
- Gazebo Harmonic 예제 world: `conveyor.sdf`, `detachable_joint.sdf`, `actor.sdf` (`/opt/ros/jazzy/opt/gz_sim_vendor/share/gz/gz-sim8/worlds/`)
- `../robot_vision` — 같은 PC에서 동작 확인된 UR + MoveIt2 + Gazebo 픽앤플레이스(흡착 방식), 회전각 추정, PySide6 GUI, 모델 비교 노트북
