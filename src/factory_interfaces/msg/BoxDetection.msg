# BoxDetection: 비전 → 분류 관리자
# 원본: docs/INTERFACES.md (바꿀 때 둘 다 고칠 것)

std_msgs/Header header          # frame_id = "world"
string color                    # BLUE | RED | GREEN | YELLOW | UNKNOWN
geometry_msgs/Point position    # 상자 윗면 중심 [m]
float32 yaw                     # 상자 긴 변(200 mm) 방향 [rad], 0 ~ π로 정규화 (집게 파지에 필수)
float32 confidence              # 0~1
int32 track_id                  # 객체 추적 ID (같은 상자는 같은 ID)
geometry_msgs/Vector3 velocity  # 상자 속도 [m/s] (벨트 방향 −y, 약 0.1)
builtin_interfaces/Time eta     # 추적 구간 진입 예상 시각
# header.stamp = 촬영 시각. 받는 쪽은 (현재 시각 − stamp) × velocity 만큼 위치를 보정
