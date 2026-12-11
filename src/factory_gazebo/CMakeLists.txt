cmake_minimum_required(VERSION 3.8)
project(factory_gazebo)

find_package(ament_cmake REQUIRED)

# world, 모델, 구역 좌표 파일을 share/factory_gazebo 아래로 설치
install(DIRECTORY worlds models config launch plugins
  DESTINATION share/${PROJECT_NAME})

# 다른 패키지가 이 패키지를 쓰면 Gazebo가 models·plugins(걷는 사람) 폴더를 찾도록 환경변수 등록
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/${PROJECT_NAME}.dsv.in")

ament_package()
