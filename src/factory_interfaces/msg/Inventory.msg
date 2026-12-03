# Inventory: 분류 관리자 → 모두 (변화 시 + 1 Hz)
# 원본: docs/INTERFACES.md (바꿀 때 둘 다 고칠 것)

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
