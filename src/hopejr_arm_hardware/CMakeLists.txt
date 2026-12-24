cmake_minimum_required(VERSION 3.8)
project(hopejr_arm_hardware)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)

add_library(
  ${PROJECT_NAME} SHARED
  src/hopejr_arm_hardware_interface.cpp   # <-- plugin class with PLUGINLIB_EXPORT_CLASS
  src/servo_bus.cpp                       # all serial communication with the servos

  src/third_party/feetech/SCS.cpp        # Feetech core code
  src/third_party/feetech/SCSCL.cpp      # SCSCL class (constructor was undefined)
  src/third_party/feetech/SCSerial.cpp   # serial transport
  src/third_party/feetech/SMS_STS.cpp    # SMS_STS class
)

ament_target_dependencies(
  ${PROJECT_NAME}
  rclcpp
  rclcpp_lifecycle
  hardware_interface
  pluginlib
)

target_include_directories(
  ${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/hopejr_arm_hardware/third_party/feetech>
  $<INSTALL_INTERFACE:include>
  $<INSTALL_INTERFACE:include/hopejr_arm_hardware/third_party/feetech>
)

pluginlib_export_plugin_description_file(hardware_interface hopejr_arm_hardware_interface.xml)

install(
  TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY include/
  DESTINATION include
)

ament_export_include_directories(include)

ament_export_libraries(${PROJECT_NAME})

ament_export_dependencies(
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
)

ament_package()

