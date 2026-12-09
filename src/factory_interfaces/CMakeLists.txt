cmake_minimum_required(VERSION 3.8)
project(factory_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

# 바꿀 때는 성민·지게차 담당이 합의하고 docs/INTERFACES.md와 DECISION.md도 같이 고칠 것
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/BoxDetection.msg"
  "msg/Interlock.msg"
  "msg/Inventory.msg"
  "msg/SafetyAlert.msg"
  "srv/StartSorting.srv"
  "srv/AskCamera.srv"
  "srv/AskAgent.srv"
  "srv/SpawnPallet.srv"
  "action/PickPlace.action"
  "action/FetchZone.action"
  DEPENDENCIES std_msgs geometry_msgs builtin_interfaces
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
