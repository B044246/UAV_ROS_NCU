cmake_minimum_required(VERSION 3.8)
project(simulink_drone_core)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 尋找依賴套件
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

# 載入 MATLAB 的標頭檔目錄
include_directories(include/simulink_drone_core)

# 編譯執行檔
add_executable(simulink_node 
  src/simulink_wrapper.cpp 
  src/Drone_basicdynamics.cpp
)

# 連結依賴套件
ament_target_dependencies(simulink_node 
  rclcpp 
  std_msgs 
  geometry_msgs 
  nav_msgs 
  tf2_ros
)

# 設定安裝路徑
install(TARGETS simulink_node DESTINATION lib/${PROJECT_NAME})

# 宣告這是一個 ament 套件 (必填項，且必須在最後一行)
ament_package()