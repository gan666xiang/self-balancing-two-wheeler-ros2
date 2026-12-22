cmake_minimum_required(VERSION 3.8)
project(balance_assist_controller)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(can_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(yaml-cpp REQUIRED)

# Create balance controller library
add_library(balance_controller_lib
  src/balance_controller.cpp
  src/controller_pure_eps_bench.cpp
  offline/eso_tcn_roll_mpc/model.cpp
  offline/eso_tcn_roll_mpc/tcn.cpp
  offline/eso_tcn_roll_mpc/software_mapping_box_active.cpp
  src/vehicle_vy_observer.cpp
  src/controller_core.cpp
  src/controller_lqr_mpc.cpp
  src/decoupled_roll_mpc.cpp
  src/controller_decoupled_mpc.cpp
  src/controller_mpc_eso.cpp
  src/controller_parameters.cpp
)

target_include_directories(balance_controller_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(balance_controller_lib
  rclcpp
  rcl_interfaces
  sensor_msgs
  std_msgs
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  Eigen3
  can_msgs
  std_srvs
  ament_index_cpp
)

target_link_libraries(balance_controller_lib yaml-cpp)

# Create balance controller executable
add_executable(balance_controller_node
  src/balance_controller_node.cpp
)

add_executable(intent_recognition_node
  src/intent_recognition_main.cpp
  src/intent_recognition_node.cpp
)

target_link_libraries(balance_controller_node balance_controller_lib)
target_link_libraries(intent_recognition_node balance_controller_lib)

# 包含头文件目录
target_include_directories(balance_controller_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIR}
)

ament_target_dependencies(balance_controller_node
  rclcpp
  rcl_interfaces
  sensor_msgs
  std_msgs
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  Eigen3
  can_msgs
  std_srvs
  ament_index_cpp
)

ament_target_dependencies(intent_recognition_node
  rclcpp
  std_msgs
  can_msgs
  std_srvs
  ament_index_cpp
)

# Install targets
install(TARGETS
  balance_controller_lib
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS
  balance_controller_node
  intent_recognition_node
  DESTINATION lib/${PROJECT_NAME}
)

# Install header files
install(DIRECTORY include/
  DESTINATION include/
)

# Install config files
install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config/
)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch/
  PATTERN "__pycache__" EXCLUDE
)

install(PROGRAMS
  scripts/run_simple_logging.sh
  scripts/run_with_logging.sh
  scripts/eps_step_test.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  rclcpp
  rcl_interfaces
  sensor_msgs
  std_msgs
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  eigen3_cmake_module
  Eigen3
  can_msgs
  std_srvs
  ament_index_cpp
  yaml-cpp
)

if(BUILD_TESTING)
  add_executable(test_decoupled_roll_mpc
    test/test_decoupled_roll_mpc.cpp src/decoupled_roll_mpc.cpp)
  target_include_directories(test_decoupled_roll_mpc PRIVATE include)
  target_link_libraries(test_decoupled_roll_mpc Eigen3::Eigen)
  add_test(NAME decoupled_roll_mpc COMMAND test_decoupled_roll_mpc)
  add_executable(test_decoupled_config test/test_decoupled_config.cpp)
  target_link_libraries(test_decoupled_config balance_controller_lib)
  add_test(NAME decoupled_config COMMAND test_decoupled_config
    ${CMAKE_CURRENT_SOURCE_DIR}/config/controller_params.yaml)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
