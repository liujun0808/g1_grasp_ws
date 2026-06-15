cmake_minimum_required(VERSION 3.5)
project(g1_grasp_motion)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(eigen3_cmake_module QUIET)
find_package(Eigen3 REQUIRED)
find_package(g1_grasp_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(pinocchio REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ruckig REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(unitree_api REQUIRED)
find_package(unitree_hg REQUIRED)

# Unitree's G1 low-level example headers provide motor_crc_hg.cpp and helper headers.
set(UNITREE_ROS2_INCLUDE_DIR "" CACHE PATH "Path to unitree_ros2/example/src/include")
if(NOT UNITREE_ROS2_INCLUDE_DIR AND DEFINED ENV{UNITREE_ROS2_ROOT})
  set(UNITREE_ROS2_INCLUDE_DIR "$ENV{UNITREE_ROS2_ROOT}/example/src/include")
endif()

find_path(UNITREE_G1_EXAMPLE_INCLUDE_DIR
  NAMES g1/g1_motion_switch_client.hpp
  HINTS
    ${UNITREE_ROS2_INCLUDE_DIR}
    $ENV{UNITREE_ROS2_INCLUDE_DIR}
    $ENV{HOME}/unitree_ros2/example/src/include
    $ENV{HOME}/unitree_ros2-master/example/src/include
)

if(NOT UNITREE_G1_EXAMPLE_INCLUDE_DIR)
  message(FATAL_ERROR
    "Cannot find g1/g1_motion_switch_client.hpp. Set UNITREE_ROS2_ROOT to the "
    "unitree_ros2 source root, or pass "
    "-DUNITREE_ROS2_INCLUDE_DIR=/path/to/unitree_ros2/example/src/include.")
endif()

add_executable(dual_arm_motion_node
  src/dual_arm_motion_node.cpp
  ${UNITREE_G1_EXAMPLE_INCLUDE_DIR}/../src/common/motor_crc_hg.cpp
)

add_executable(arm_fk_state_node
  src/arm_fk_state_node.cpp
)

add_executable(right_wrist_motor_test_node
  src/right_wrist_motor_test_node.cpp
  ${UNITREE_G1_EXAMPLE_INCLUDE_DIR}/../src/common/motor_crc_hg.cpp
)

add_executable(inspire_hand_command
  src/inspire_hand_command.cpp
)

target_include_directories(dual_arm_motion_node PRIVATE
  include
  ${EIGEN3_INCLUDE_DIRS}
  ${UNITREE_G1_EXAMPLE_INCLUDE_DIR}
  ${UNITREE_G1_EXAMPLE_INCLUDE_DIR}/common
)

target_include_directories(arm_fk_state_node PRIVATE
  include
  ${EIGEN3_INCLUDE_DIRS}
)

target_include_directories(right_wrist_motor_test_node PRIVATE
  include
  ${UNITREE_G1_EXAMPLE_INCLUDE_DIR}
  ${UNITREE_G1_EXAMPLE_INCLUDE_DIR}/common
)

target_include_directories(inspire_hand_command PRIVATE
  /usr/local/include/ddscxx
  /usr/local/include/iceoryx/v2.0.2
)

ament_target_dependencies(dual_arm_motion_node
  g1_grasp_interfaces
  geometry_msgs
  rclcpp
  sensor_msgs
  unitree_hg
)

ament_target_dependencies(arm_fk_state_node
  rclcpp
  sensor_msgs
  unitree_hg
)

ament_target_dependencies(right_wrist_motor_test_node
  rclcpp
  unitree_api
  unitree_hg
)

target_link_libraries(dual_arm_motion_node
  pinocchio::pinocchio
  ruckig::ruckig
)

target_link_libraries(inspire_hand_command
  unitree_sdk2
  ddsc
  ddscxx
  rt
  pthread
)

target_link_libraries(arm_fk_state_node
  pinocchio::pinocchio
)

install(TARGETS
  dual_arm_motion_node
  arm_fk_state_node
  right_wrist_motor_test_node
  inspire_hand_command
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY models
  DESTINATION share/${PROJECT_NAME}
)

ament_export_include_directories(include)

ament_package()
