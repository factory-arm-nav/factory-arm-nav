# SafetyAlert: 안전 모니터 → 관제 GUI, 업무 화면
# 원본: docs/INTERFACES.md (바꿀 때 둘 다 고칠 것)

std_msgs/Header header
uint8 LEVEL_INFO=0
uint8 LEVEL_CAUTION=1
uint8 LEVEL_DANGER=2
uint8 level
string type                     # PERSON_NEAR | PERSON_ON_PATH | PERSON_FALLEN | PERSON_UNAWARE | ESTOP | CAMERA_LOST | MONITOR_LOST
float32 distance                # [m], 모르면 -1
string message                  # 화면 표시용 한국어 문장
