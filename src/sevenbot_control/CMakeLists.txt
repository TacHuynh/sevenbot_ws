cmake_minimum_required(VERSION 3.8)
project(sevenbot_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)

# Use pkg-config to find libserial, which is more robust
find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBSERIAL REQUIRED libserial)

add_library(sevenbot_system_hardware SHARED
  src/sevenbot_system_hardware.cpp
)

target_include_directories(sevenbot_system_hardware PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  ${LIBSERIAL_INCLUDE_DIRS}
)

target_link_libraries(sevenbot_system_hardware
  ${LIBSERIAL_LIBRARIES}
)

ament_target_dependencies(sevenbot_system_hardware
  "rclcpp"
  "rclcpp_lifecycle"
  "hardware_interface"
  "pluginlib"
)

pluginlib_export_plugin_description_file(hardware_interface src/sevenbot_hardware.xml)

install(TARGETS
  sevenbot_system_hardware
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY
  include/
  DESTINATION include
)

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

