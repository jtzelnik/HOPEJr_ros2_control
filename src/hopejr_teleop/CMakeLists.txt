cmake_minimum_required(VERSION 3.8)
project(hopejr_teleop)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)

add_executable(velocity_to_position_node src/velocity_to_position_node.cpp)
add_executable(hopejr_arm_joy src/hopejr_arm_joy.cpp)

ament_target_dependencies(velocity_to_position_node
  rclcpp
  std_msgs
  sensor_msgs
  trajectory_msgs
)

ament_target_dependencies(hopejr_arm_joy 
  rclcpp 
  sensor_msgs 
  std_msgs
)

install(TARGETS
  velocity_to_position_node
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS
  hopejr_arm_joy
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
