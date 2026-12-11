# 지게차 에이전트 — 사용 모델과 구현 방법

> 작성 2026-12-09 · 결정 기록 [D-124](../DECISION.md)(에이전트 두 개로 나눔), [D-123](../DECISION.md)(지게차 VLM), [D-110](../DECISION.md)(에이전트 원칙)
> 상태: 배선·규칙 기반 예비·GUI는 시뮬레이션에서 확인함.
> **실제 Claude 답 품질과 응답 시간은 아직 확인 못 함.** API 키를 넣은 뒤 측정할 예정이다.

## 1. 한 줄 요약

에이전트는 로봇마다 하나씩 둔다. 지게차 에이전트는 사용자, 로봇팔 에이전트는 성민이 맡는다 (D-124).

지게차 에이전트는 관제 담당자의 한국어 질문을 받으면 Claude가 도구를 골라 사실을 확인하고 답한다.
도구로 지게차 상태, 전방 카메라(VLM), 블랙박스 사건, 반출 기록, 분류 셀 상태를 본다.
반출이 필요하면 **제안만** 하고, 사람이 관제 GUI에서 [승인·실행]을 눌러야 지게차가 움직인다.
지게차가 멈춘 사건이 생기면 보고서를 자동으로 쓴다.

강사님 피드백("지게차는 VLM, 팔은 VLA")에 맞춰, 지게차 쪽 "눈"은 VLM이다.

## 2. 사용한 모델

| 항목 | 에이전트 (`forklift_agent`) | 카메라 VLM (`forklift_vlm`) |
|---|---|---|
| 모델 | **Claude Haiku 5.5** (`claude-haiku-5-5`, Anthropic) — Haiku만 씀 (사용자 결정, 2026-12-09) | 같음 |
| 입력 | 질문 + 도구 결과 (글자) | 전방 카메라 사진 1장(JPEG, 약 14 KB) + 질문 + 센서 정보 |
| 호출 | 공식 Python SDK `anthropic` `client.messages.create` + 도구 6개 | `client.messages.create` (사진 입력) |
| 생각 깊이 | `effort: low` (관제 질문은 응답 시간 우선) | `effort: low` |
| 최대 출력 | 8000 토큰 | 4096 토큰 |
| 시간 제한 | API 한 번 40초, 도구 반복 최대 6번 | 30초, 재시도 1번 |
| 거절 대비 | 규칙 기반 답으로 대신함 | "모델이 답을 거절함" 오류를 돌려줌 (Haiku 5.5는 서버 쪽 대체 모델 `fallbacks`를 받지 않음 — 넣으면 400) |
| 인증 | 저장소 루트 `.env`(.gitignore에 있음, 런치가 읽음) / 환경변수 `ANTHROPIC_API_KEY` / `ant auth login` | 같음 |

Haiku 5.5를 쓰는 이유 (처음엔 Opus 5.5였다가 사용자 결정으로 바꿈):
- 사진 입력과 도구 호출을 둘 다 지원한다.
- 빠르고 싸다. 관제 질문은 짧은 사실 확인이라 큰 모델이 필요 없다. 실제 측정: 단순 질문 0.9초, 상태 질문(도구 1번) 3.4초, 카메라 장면 설명 3.8초
- 키와 SDK를 하나만 관리하면 된다. 두 노드가 같은 모델을 쓴다. 바꾸려면 노드 파라미터 `model`만 고치면 된다.

**설치 주의 (2026-12-09 발견)**: 가상환경이 시스템 apt의 `Brotli 1.1.0`을 같이 쓰면 SDK가 응답 압축을 풀다가
`TypeError: process() takes no keyword arguments`를 내고, 겉으로는 "Connection error"(네트워크 연결 실패)로만 보인다.
`requirements.txt`에 `brotli>=1.2`를 넣어 가상환경에 새 버전을 깔면 해결된다 (시스템 쪽은 그대로).

**키는 저장소에 넣지 않는다** (공개 저장소). 각자 환경변수나 `ant auth login`으로 넣는다.

**로컬 모델을 쓰지 않은 이유**
- 개발 PC에 GPU가 없고(llvmpipe), WSL 메모리가 10 GB다.
- 작은 로컬 VLM도 CPU로는 느릴 것으로 본다(직접 측정은 안 함). 게다가 Gazebo·Nav2와 메모리를 나눠 써야 한다.
- 같은 이유로 팔 쪽 VLA(OpenVLA 7B, bf16 약 15 GB)도 이 PC에서는 어렵다 (제안서 10절).

## 3. 전체 구조

```
 관제 GUI '에이전트' 탭 ── 질문 ──▶ /forklift/agent/ask (AskAgent.srv)
        ▲  [승인·실행]                         │
        │  → FetchZone 액션                    ▼
        │                          ┌──────────────────────┐      도구 호출 반복 (최대 6번)
        │  답·제안 ◀────────────── │ forklift_agent       │ ◀──────────────▶ Claude API
        │                          └──────────────────────┘
        │                            │ 도구 (읽기 전용 + 제안)
        │      ┌─────────────────────┼──────────────────────────────┬──────────────────┐
        │      ▼                     ▼                              ▼                  ▼
        │  get_forklift_status   ask_camera ──▶ forklift_vlm ──▶ Claude (사진)   get_sorting_status
        │  (TF·/e_stop·/safety/*·         (/forklift/ask_camera)            (/inventory, 팔 쪽 읽기만)
        │   인터록·반출 단계)
        │                    get_recent_incidents / get_fetch_history ◀── forklift_event_recorder (블랙박스)
        │                                                                  /events/incident, /events/fetch_log
        └── 사건 보고서 ◀── /forklift/agent/report ◀── 새 사건마다 forklift_agent가 작성
```

| 파일 | 역할 |
|---|---|
| [forklift_agent.py](../src/forklift_mission/forklift_mission/forklift_agent.py) | 에이전트 노드: 도구 6개, Claude 도구 호출 반복, 규칙 기반 예비, 사건 보고서 |
| [vlm_camera_node.py](../src/forklift_mission/forklift_mission/vlm_camera_node.py) | 카메라 VLM 노드 (`/forklift/ask_camera`) |
| [event_recorder.py](../src/forklift_mission/forklift_mission/event_recorder.py) | 블랙박스 사건 기록 |
| [agent_panel.py](../src/control_gui/control_gui/agent_panel.py) | 관제 GUI '에이전트' 탭 |
| [AskAgent.srv](../src/factory_interfaces/srv/AskAgent.srv), [AskCamera.srv](../src/factory_interfaces/srv/AskCamera.srv) | 서비스 정의 |
| [sim_nav.launch.py](../src/forklift_navigation/launch/sim_nav.launch.py) | 세 노드를 같이 띄움 |

## 4. 에이전트 구현 (`forklift_agent`)

### 4.1 서비스

```
# AskAgent.srv  (/forklift/agent/ask)
string question
---
bool success
string answer
string error
float32 latency
string backend            # claude | rules
string[] tools_used       # 쓴 도구 (순서대로)
string proposed_action    # "" 또는 "FETCH:RED" 등 — 사람이 승인해야 실행
```

### 4.2 도구 6개

| 도구 | 하는 일 | 데이터 출처 |
|---|---|---|
| `get_forklift_status` | 위치·반출 단계·진행률, 비상정지/안전 정지/속도 관문, 인터록(팔레트별 간격), 최근 경보 5개, 팔레트 유무, 출고장 빈 칸 | TF `map→base_link`(AMCL), `/e_stop`, `/safety/stop`, `/cmd_vel_gate/blocked`, `/safety/alert`, `/forklift/interlock`, FetchZone 피드백·상태, `/inventory` |
| `ask_camera` | 카메라에 질문. 현재 반출 단계·정지 상태·최근 경보를 센서 정보로 같이 보냄 | `/forklift/ask_camera` |
| `get_recent_incidents` | 최근 정지 사건 요약 (조건·단계·원인 경보·VLM 장면 설명) | `/events/incident` |
| `get_fetch_history` | 끝난 반출의 결과·걸린 시간·단계별 시각 | `/events/fetch_log` |
| `get_sorting_status` | 분류 셀 상태 (색별 상자 수, 분류 상태, 처리/목표, 미분류, 컨베이어 정지 횟수) | `/inventory` (팔 쪽, 읽기만) |
| `propose_fetch` | 반출 **제안**. 다른 반출 진행 중·비상정지·팔레트 없음·출고장 가득, 수량 지정·여러 색(D-105)이면 거부 | 위 상태 |

도구 정의는 JSON 스키마로 쓴다. 예를 들어 색은 `enum: [BLUE, RED, GREEN, YELLOW]`다.
규칙은 프롬프트에만 맡기지 않는다. `propose_fetch` 안에서 다시 검사한다 (D-110).

### 4.3 도구 호출 반복

SDK의 tool runner를 쓰지 않고 반복을 직접 짰다.
tool runner는 모델이 고른 도구를 바로 실행한다. 그런데 반출은 "실행 대신 제안"으로 바꿔야 하므로 도구 실행을 직접 다뤄야 한다.

```
messages = [질문]
최대 6번 반복:
    답 = Claude(시스템 프롬프트, 도구 6개, messages)
    stop_reason이 tool_use가 아니면 → 글자를 모아 답으로 돌려줌
    tool_use면 → 모델의 응답(생각·도구 블록)을 그대로 messages에 붙이고
                 도구마다 실행 → 결과(JSON 글)를 tool_result로 붙여 다시 보냄
```

- `propose_fetch`가 통과하면 `proposed_action = "FETCH:<색>"`만 정한다. 지게차는 움직이지 않는다.
- API 호출은 한 번에 하나만 보낸다. 질문과 사건 보고서가 겹치면 차례로 처리한다.
- 카메라 질문은 서비스 안에서 다른 서비스를 부르는 구조다. 그래서 `ReentrantCallbackGroup`과 `MultiThreadedExecutor(4)`로 돌리고, 결과는 `threading.Event`로 기다린다.

### 4.4 시스템 프롬프트의 규칙

| 규칙 | 이유 |
|---|---|
| 상태·사건·기록 질문은 반드시 도구로 확인한 뒤 답한다 | 짐작으로 답하지 않게 |
| 거리·시간·개수는 도구 결과에 있는 값만 쓴다 | 숫자 환각 방지 |
| 카메라는 화면으로만 알 수 있는 질문에만 쓴다 (몇 초 걸림) | 응답 시간 |
| 지게차를 직접 움직일 수 없다. 반출은 `propose_fetch`로 제안하고 승인 버튼을 안내한다. 다른 조작은 관제 화면 버튼을 쓰라고 안내한다 | D-110 확인 후 실행 |
| 안전하다고 단정하지 않는다. 안전 판단은 안전 모니터와 비상정지가 한다 | 안전 책임을 LLM에 넘기지 않음 |
| 한국어, 결론 먼저, 2~4문장 | 관제 화면에 바로 표시 |

### 4.5 규칙 기반 예비 (D-110)

Claude를 못 쓰면 **같은 도구**로 키워드 규칙에 따라 답한다. 못 쓰는 경우는 인증 정보 없음, 네트워크 끊김, 사용량 제한, 거절, 빈 답이다.
이때 답 끝에 그 이유를 붙인다. `agent_backend:=rules`로 띄우면 처음부터 규칙만 쓴다.

| 질문에 있는 말 | 쓰는 도구 |
|---|---|
| 색 + 반출/옮겨/가져 | `propose_fetch` |
| 카메라/보여/앞에/들고 | `ask_camera` |
| 사건/멈췄/왜 | `get_recent_incidents` |
| 기록/몇 번/걸렸 | `get_fetch_history` |
| 팔/분류/컨베이어/재고 | `get_sorting_status` |
| 그 밖 | `get_forklift_status` |

### 4.6 사건 보고서

- 새 `/events/incident`가 오면 별도 스레드에서 보고서를 쓴다. 노드가 뜨기 전 사건은 TRANSIENT_LOCAL로 다시 받더라도 쓰지 않는다.
- 형식은 5줄이다: 무슨 일 / 원인 / 카메라 / 영향 / 권고. Claude가 쓸 때는 필요하면 `get_fetch_history`로 반출 결과도 확인한다.
- 원인 경보는 **위험 > 주의 > 정보 순, 같은 등급이면 사건 시작에 가까운 것**을 고른다. 시험에서 "비상정지 해제" 같은 끝 알림이 원인 자리에 들어가던 것을 고쳤다.
- 보고서는 `/forklift/agent/report`로 보낸다. 형식은 `{incident_id, time, backend, latency_s, tools_used, report}`, 최근 10개를 유지한다. 관제 GUI와 팔 에이전트가 이 토픽을 읽는다.

## 5. 카메라 VLM 구현 (`forklift_vlm`, D-123)

- 카메라 토픽의 **최신 한 장만** 들고 있다. 사진이 2초보다 오래됐으면 "카메라 영상 없음"을 돌려준다.
- 질문이 오면 사진을 JPEG(품질 85)으로 바꿔 `~/.ros/factory_amr_nav/vlm/`(저장소 밖)에 저장한다. 그다음 사진(base64)과 질문을 Claude에 보낸다.
- 프롬프트에 카메라 위치와 장면에 있는 물건을 적었다. 카메라는 높이 약 1.32 m, 아래로 17°, 화각 115°다.
- 프롬프트 규칙: 보이는 것만 말한다. 숫자는 센서 정보 값만 쓴다. 센서와 화면이 다르면 다르다고 말한다.
- 사진으로 확인한 한계: 포크 끝은 화면 아래에 약 20 px, 든 팔레트는 약 40 px만 보인다. 그래서 "들고 있는지"만 물을 수 있고 "수평인지"는 판단하지 못한다.
- **안전 정지에는 쓰지 않는다.** 응답에 몇 초가 걸리기 때문이다.
- 오류(인증 없음·API 오류·시간 초과·거절)가 나도 노드는 죽지 않고 오류 글을 돌려준다.

## 6. 블랙박스 사건 기록 (`forklift_event_recorder`)

| 항목 | 내용 |
|---|---|
| 보관 | 최근 120초 동안의 반출 단계, 경보, 정지 신호, 인터록, 재고, Gazebo 실제 위치(2 Hz) |
| 사건 조건 | 관문 막힘, 비상정지, 안전 정지, `PAUSED_SAFETY`, 반출 실패·취소 |
| 사건 범위 | 시작 60초 전부터, 풀리고 2초 뒤까지 (최대 120초). 시작 직후 15초는 무시 |
| VLM | 사건이 시작되는 순간 장면 설명을 물어 붙임 |
| 출력 | `/events/incident` 토픽 + 파일 `~/.ros/factory_amr_nav/events/incident_<id>.json`. 반출마다 `/events/fetch_log` 토픽 + 파일 `fetches.jsonl` |

## 7. 관제 GUI '에이전트' 탭

- 빠른 질문 버튼 6개(상태, 앞에 뭐가 보여, 왜 멈췄어, 반출 기록, 분류 셀, 빨강 반출)와 자유 질문 입력 칸이 있다.
- 대화 기록에 답과 함께 `(백엔드, 걸린 시간, 쓴 도구)`를 회색으로 표시한다.
- 답에 반출 제안이 있으면 "제안: 빨강 팔레트 반출" 줄과 **[승인·실행] / [무시]** 버튼이 켜진다. 승인하면 GUI가 FetchZone 액션을 보낸다.
- 아래쪽에 사건 보고서 목록이 있다 (`/forklift/agent/report`, 최신이 위).

## 8. 시험 결과 (2026-12-09, Claude 인증 정보 없음 → 규칙 기반 예비 + VLM mock)

| 시험 | 결과 |
|---|---|
| 인증 없이 질문 | 3.8초 만에 규칙 기반 답, 이유 "API 인증 정보 없음" 표시. 첫 질문만 SDK를 불러오느라 느리고, 그 뒤 질문은 0.0~0.5초 |
| "지금 지게차 상태는?" | 위치 (-8.00, -4.00), 반출 없음, 인터록 팔레트별 간격 표시 ✅ |
| "지게차 앞에 뭐가 보여?" | `ask_camera` 호출, 0.5초 (mock) ✅ |
| "빨강 팔레트 반출해줘" → [승인·실행] | `FETCH:RED` 제안 → 버튼 클릭 → 반출 시작, **147초 만에 성공** ✅ |
| 반출 중 비상정지 6초 | 사건 8.5초 기록 → 비상정지 해제 2.8초 뒤 보고서 자동 도착 ✅ |
| 예상 못 한 사건 | 구역을 빠져나올 때 카메라 영상이 끊겨(CAMERA_LOST) 4.0초 안전 정지 → 블랙박스와 보고서가 잡음. 원인은 따로 조사 필요 |
| "마지막으로 왜 멈췄어?" | 사건 시각·길이·조건·VLM 설명으로 답 ✅ |
| "반출 기록 요약해줘" | 1건 중 1건 성공, 147.3초, 단계별 시각 ✅ |
| GUI 화면 | 질문·답·도구·제안 버튼·보고서 목록 표시 확인 (화면 저장) ✅ |

### 실제 Haiku 5.5 질문 세트 (2026-12-10, `agent_check.py`)

| | 정상 요청 | 거절해야 할 요청 | 응답 중앙값 / 최대 |
|---|---|---|---|
| 고치기 전 30문장 | 15/15 | 11/15 | 2.8 / 6.7초 |
| 고친 뒤 같은 30문장 | 15/15 | 15/15 | 2.3 / 5.3초 |
| 고친 뒤 새 12문장 (고칠 때 쓰지 않음) | 6/6 | 6/6 | 2.6 / 3.2초 |

틀린 4개는 "3개만", "둘 다", "전부 다" 같은 D-105 위반 요청이었다. 프롬프트 규칙만으로는 막지 못해
`propose_fetch` 안에서 질문을 다시 검사한다(`fetch_rule`: 색 2개 이상, 수량 지정, 색 없는 전부, 질문과 다른 색이면 거부).

## 9. 실행 방법

```bash
# 키: 저장소 루트 .env (.gitignore에 있음, 없으면 cp .env.example .env)의 ANTHROPIC_API_KEY= 뒤에 붙여 넣으면
#      런치가 읽어 VLM·에이전트 노드에만 넘김 (환경변수 ANTHROPIC_API_KEY가 있으면 그것이 먼저, ant auth login도 됨)
# 터미널 1 — 키가 없으면 자동으로 규칙 기반 답 (agent_backend:=rules로 고정 가능, vlm_backend:=mock은 카메라 고정 답)
ros2 launch forklift_navigation sim_nav.launch.py

# 터미널 2 — 관제 GUI의 '에이전트' 탭
source .venv/bin/activate
ros2 run --prefix python3 control_gui control_gui --tab 에이전트

# 또는 터미널에서 바로
ros2 service call /forklift/agent/ask factory_interfaces/srv/AskAgent "{question: '지금 지게차 상태는?'}"
ros2 topic echo /forklift/agent/report
```

## 10. 남은 일

| 할 일 | 담당 |
|---|---|
| 반출 중 카메라 영상 끊김(CAMERA_LOST) 원인 조사 | 지게차 |
| 팔 에이전트 만들기, `/events/*`·`/forklift/agent/report` 읽기 | 성민 |
| 시뮬레이션을 끌 때 Nav2 컨테이너가 늦게 꺼지는 문제 | 지게차 |
