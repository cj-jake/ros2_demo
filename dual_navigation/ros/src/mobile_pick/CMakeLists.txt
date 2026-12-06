cmake_minimum_required(VERSION 3.22)
project(mobile_pick)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(shape_msgs REQUIRED)

add_executable(base_guard src/base_guard.cpp)
target_link_libraries(base_guard PRIVATE rclcpp::rclcpp sensor_msgs::sensor_msgs__rosidl_typesupport_cpp
  nav_msgs::nav_msgs__rosidl_typesupport_cpp std_msgs::std_msgs__rosidl_typesupport_cpp
  geometry_msgs::geometry_msgs__rosidl_typesupport_cpp)

add_executable(pick_mission src/mission.cpp)
target_link_libraries(pick_mission PRIVATE rclcpp::rclcpp rclcpp_action::rclcpp_action
  sensor_msgs::sensor_msgs__rosidl_typesupport_cpp nav_msgs::nav_msgs__rosidl_typesupport_cpp
  std_msgs::std_msgs__rosidl_typesupport_cpp std_srvs::std_srvs__rosidl_typesupport_cpp
  geometry_msgs::geometry_msgs__rosidl_typesupport_cpp nav2_msgs::nav2_msgs__rosidl_typesupport_cpp
  control_msgs::control_msgs__rosidl_typesupport_cpp moveit_msgs::moveit_msgs__rosidl_typesupport_cpp
  shape_msgs::shape_msgs__rosidl_typesupport_cpp)

add_executable(visual_driver src/visual_driver.cpp)
target_link_libraries(visual_driver PRIVATE rclcpp::rclcpp rclcpp_action::rclcpp_action
  sensor_msgs::sensor_msgs__rosidl_typesupport_cpp nav_msgs::nav_msgs__rosidl_typesupport_cpp
  geometry_msgs::geometry_msgs__rosidl_typesupport_cpp nav2_msgs::nav2_msgs__rosidl_typesupport_cpp)
set(POLICY "${CMAKE_CURRENT_SOURCE_DIR}/../../../visual_nav/depth_policy.txt")

if(BUILD_TESTING)
  enable_testing()
  add_executable(guard_test test/guard_test.cpp)
  target_include_directories(guard_test PRIVATE src)
  add_test(NAME cxx_motion_interlocks COMMAND guard_test)
  add_executable(depth_policy_test test/depth_policy_test.cpp)
  target_include_directories(depth_policy_test PRIVATE src)
  add_test(NAME cxx_visual_checkpoint COMMAND depth_policy_test "${POLICY}")
endif()

install(TARGETS base_guard pick_mission visual_driver DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(FILES "${POLICY}" DESTINATION share/${PROJECT_NAME}/config)
ament_package()
