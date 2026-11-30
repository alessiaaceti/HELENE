cmake_minimum_required(VERSION 3.8)
project(controller_helene)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# ==========================================
# 1. Find Dependencies
# ==========================================
find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(controller_interface REQUIRED)
find_package(helene_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)

# ==========================================
# 2. Hardware Interface Library
# ==========================================
add_library(helene_hardware_interface SHARED 
  src/helene_hardware_interface.cpp
)

target_include_directories(helene_hardware_interface PUBLIC
  include
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(helene_hardware_interface
  hardware_interface
  pluginlib
  rclcpp
  controller_interface
  helene_msgs
)

# --- MODIFICATO QUI: Dipendenza corretta per la libreria ---
if(TARGET helene_msgs__rosidl_typesupport_cpp)
  add_dependencies(helene_hardware_interface helene_msgs__rosidl_typesupport_cpp)
endif()

# ==========================================
# 3. Executables (Nodes)
# ==========================================

# --- Force Feedback Node ---
add_executable(force_feedback_node src/force_feedback_node.cpp)
target_include_directories(force_feedback_node PRIVATE ${orocos_kdl_INCLUDE_DIRS})
ament_target_dependencies(force_feedback_node
  rclcpp
  geometry_msgs
  std_msgs
  sensor_msgs
  kdl_parser
  helene_msgs
  tf2
  tf2_ros
)

# --- Node dependencies for message generation ---
if(TARGET helene_msgs__rosidl_typesupport_cpp)
  add_dependencies(force_feedback_node helene_msgs__rosidl_typesupport_cpp)
endif()

# --- Mock Force Sensor ---
add_executable(mock_force_sensor src/mock_force_sensor.cpp)
ament_target_dependencies(mock_force_sensor rclcpp geometry_msgs tf2 tf2_ros)

# --- Helene Joystick Teleop ---
add_executable(helene_joystick_teleop src/helene_joystick_teleop.cpp)
ament_target_dependencies(helene_joystick_teleop rclcpp sensor_msgs geometry_msgs)

# --- Helene Force Servo Teleop ---
add_executable(helene_force_servo_teleop src/helene_force_servo_teleop.cpp)
ament_target_dependencies(helene_force_servo_teleop rclcpp geometry_msgs std_msgs)

# --- Raw Measurements to Wrench Converter ---
add_executable(raw_meas_to_wrench src/raw_meas_to_wrench.cpp)
ament_target_dependencies(raw_meas_to_wrench rclcpp geometry_msgs)

ament_target_dependencies(helene_force_servo_teleop rclcpp geometry_msgs std_msgs tf2_ros tf2_geometry_msgs)


# --- Screw insertion (force-guided, spiral search) ---
add_executable(screw_insertion_node src/screw_insertion_node.cpp)
target_include_directories(screw_insertion_node PRIVATE include)
target_include_directories(screw_insertion_node PRIVATE ${orocos_kdl_INCLUDE_DIRS})
target_link_libraries(screw_insertion_node ${orocos_kdl_LIBRARIES})
ament_target_dependencies(screw_insertion_node rclcpp geometry_msgs sensor_msgs std_msgs std_srvs kdl_parser tf2 tf2_ros tf2_geometry_msgs)

# --- Safety gate (the only publisher of the final command topics) ---
add_executable(safety_gate_node src/safety_gate_node.cpp)
target_include_directories(safety_gate_node PRIVATE include)
ament_target_dependencies(safety_gate_node rclcpp geometry_msgs std_msgs std_srvs helene_msgs)

# --- MOCK force monitor heartbeat (tests and simulation only: it checks nothing) ---
add_executable(mock_safety_monitor src/mock_safety_monitor.cpp)
ament_target_dependencies(mock_safety_monitor rclcpp std_srvs helene_msgs)

# ==========================================
# 4. Plugins Export
# ==========================================
pluginlib_export_plugin_description_file(hardware_interface helene_hardware.xml)

# ==========================================
# 5. Install Targets
# ==========================================

# Install Hardware Interface Library
install(
  TARGETS helene_hardware_interface
  EXPORT export_helene_hardware_interface
  DESTINATION lib
)

# Install Node Executables
install(
  TARGETS 
    force_feedback_node
    mock_force_sensor
    helene_joystick_teleop
    helene_force_servo_teleop
    raw_meas_to_wrench
    screw_insertion_node
    safety_gate_node
    mock_safety_monitor
  DESTINATION lib/${PROJECT_NAME}
)

# Install Directories & Files
install(PROGRAMS scripts/sim_go_to_start.py scripts/sim_force_sensor.py scripts/sim_hand_guiding_demo.py scripts/run_handguiding_demo.sh DESTINATION lib/${PROJECT_NAME})

install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

install(
  DIRECTORY config launch worlds
  DESTINATION share/${PROJECT_NAME}
)

install(
  FILES helene_hardware.xml
  DESTINATION share/${PROJECT_NAME}
)

# ==========================================
# 5b. Unit tests (offline, no ROS graph, no Gazebo)
# ==========================================
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_force_monitor test/test_force_monitor.cpp)
  target_include_directories(test_force_monitor PRIVATE include)
  ament_add_gtest(test_insertion_limits test/test_insertion_limits.cpp)
  target_include_directories(test_insertion_limits PRIVATE include)
  ament_add_gtest(test_safety_gate test/test_safety_gate.cpp)
  target_include_directories(test_safety_gate PRIVATE include)

  # launch_testing: real gate process + mock monitor + fake producers, isolated ROS graph
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_safety_gate_launch.py TIMEOUT 120)
  add_launch_test(test/test_producers_launch.py TIMEOUT 120)
  add_launch_test(test/test_gate_death_launch.py TIMEOUT 120)
  # F2a: real HeleneHardwareInterface in ros2_control_node, fake ESP32 telemetry, no firmware
  add_launch_test(test/test_f2a_launch.py TARGET test_f2a TIMEOUT 150)
  # same test with F2a disabled: the kill MUST leave a renewed stale command (negative control)
  add_launch_test(test/test_f2a_launch.py TARGET test_f2a_negative_control TIMEOUT 150
    ENV GATE_ALIVE_TIMEOUT=0)
  add_test(NAME test_no_bypass_sources COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/test/test_no_bypass_sources.py)
endif()

# ==========================================
# 6. Ament Package
# ==========================================
ament_package()