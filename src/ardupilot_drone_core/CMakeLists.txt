cmake_minimum_required(VERSION 3.8)
project(ardupilot_drone_core)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

include_directories(include)

# 編譯 ArduPilot (ArduCopter AC_AttitudeControl + AP_MotorsMatrix) 200Hz 飛控核心節點
add_executable(ardupilot_flight_controller_node src/ardupilot_flight_controller_node.cpp)
ament_target_dependencies(ardupilot_flight_controller_node
  rclcpp
  std_msgs
  geometry_msgs
  nav_msgs
)

install(TARGETS
  ardupilot_flight_controller_node
  DESTINATION lib/${PROJECT_NAME}
)

# 安裝 MAVLink / SITL 橋接節點腳本
install(PROGRAMS
  scripts/ardupilot_mavlink_bridge.py
  scripts/sim_mavlink_gcs_bridge.py
  scripts/gazebo_h7v1_twin.py
  DESTINATION lib/${PROJECT_NAME}
)

# 安裝 ArduCopter 參數檔與標頭檔
install(DIRECTORY
  include/
  DESTINATION include
)

install(DIRECTORY
  config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
