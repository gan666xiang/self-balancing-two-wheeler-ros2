cmake_minimum_required(VERSION 3.8)
project(can_sender_pkg)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(can_msgs REQUIRED)

# 主节点 - CAN发送器
add_executable(can_sender_node src/can_sender.cpp)
ament_target_dependencies(can_sender_node
  rclcpp
  std_msgs
  can_msgs
)

# 安装可执行文件
install(TARGETS
  can_sender_node
  DESTINATION lib/${PROJECT_NAME}
)

# 推荐：条件安装，避免路径不存在报错
if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/launch)
  install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
endif()

if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/config)
  install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
endif()

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
