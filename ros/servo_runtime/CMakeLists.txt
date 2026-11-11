cmake_minimum_required(VERSION 3.16)
project(openarm_web_servo_runtime LANGUAGES CXX)

# Standalone private executable: link the installed Humble ABI, never rebuild ROS.
find_package(ament_cmake REQUIRED)
find_package(moveit_servo 2.5.10 EXACT REQUIRED CONFIG)
find_package(moveit_ros_planning REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_srvs REQUIRED)

if(TARGET moveit_servo::moveit_servo_lib AND TARGET moveit_servo::moveit_servo_lib_parameters)
  set(servo_libraries moveit_servo::moveit_servo_lib moveit_servo::moveit_servo_lib_parameters)
elseif(TARGET moveit_servo_lib AND TARGET moveit_servo_lib_parameters)
  set(servo_libraries moveit_servo_lib moveit_servo_lib_parameters)
else()
  message(FATAL_ERROR "Installed moveit_servo does not export the Humble 2.5.10 public targets")
endif()

add_executable(openarm_web_servo_node servo_node.cpp)
target_compile_features(openarm_web_servo_node PRIVATE cxx_std_17)
ament_target_dependencies(openarm_web_servo_node rclcpp std_srvs moveit_ros_planning)
target_link_libraries(openarm_web_servo_node ${servo_libraries})
set_target_properties(openarm_web_servo_node PROPERTIES
  RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}")
