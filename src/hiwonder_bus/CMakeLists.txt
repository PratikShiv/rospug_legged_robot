cmake_minimum_required(VERSION 3.8)
project(hiwonder_bus)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_ros REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ServoState.msg"
  "srv/SetServoTarget.srv"
  "srv/GetServoStates.srv"
  DEPENDENCIES std_msgs sensor_msgs
)

add_library(hiwonder_bus_lib
  include/hiwonder_bus/protocol.cpp
  include/hiwonder_bus/serial_transport.cpp
  include/hiwonder_bus/servo_bus.cpp
  include/hiwonder_bus/bus_scheduler.cpp
)

target_include_directories(hiwonder_bus_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(hiwonder_bus_lib rclcpp sensor_msgs std_msgs)

add_executable(hiwonder_bus_cli include/hiwonder_bus/bus_cli.cpp)
target_link_libraries(hiwonder_bus_cli PRIVATE hiwonder_bus_lib)

add_executable(servo_bus_node src/servo_bus_node.cpp)
target_link_libraries(servo_bus_node PRIVATE
  hiwonder_bus_lib
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
  ${diagnostic_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${std_srvs_TARGETS}
  ${PROJECT_NAME}__rosidl_generator_cpp
  ${PROJECT_NAME}__rosidl_typesupport_cpp
)

install(TARGETS hiwonder_bus_lib
  EXPORT export_hiwonder_bus
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS hiwonder_bus_cli servo_bus_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_export_include_directories(include)
ament_export_dependencies(rclcpp sensor_msgs diagnostic_msgs std_msgs std_srvs rosidl_default_runtime)
ament_export_targets(export_hiwonder_bus HAS_LIBRARY_TARGET)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
