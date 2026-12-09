# Interlock: 지게차 → 분류 관리자·관제 GUI (D-114, D-122)
# 원본: docs/INTERFACES.md (바꿀 때 둘 다 고칠 것)
# 토픽 /forklift/interlock, TRANSIENT_LOCAL. 바뀔 때 + 2 Hz로 보냄 → 받는 쪽은 2초 넘게 안 오면 전부 막힌 것으로 봄

std_msgs/Header header
bool[4] blocked                 # [BLUE, RED, GREEN, YELLOW] (Inventory와 같은 순서). true면 팔이 그 팔레트에 놓지 않음
float32[4] gap                  # 지게차 외곽 ~ 그 팔레트 간격 [m], 모르면 -1
bool pose_ok                    # false = 지게차 위치를 몰라 전부 막음
string reason                   # 화면 표시용 한국어 (예: "뒤 통로 작업 중 (빨강 0.42 m)")
