cmake_minimum_required(VERSION 3.5)
project(usv_line_follow)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_bt_navigator REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(usv_nav_msgs REQUIRED)
find_package(usv_interfaces REQUIRED)

set(dependencies
  rclcpp
  rclcpp_action
  rclcpp_lifecycle
  behaviortree_cpp_v3
  geometry_msgs
  nav_msgs
  nav2_msgs
  nav2_util
  nav2_costmap_2d
  nav2_bt_navigator
  tf2
  tf2_ros
  std_msgs
  std_srvs
  visualization_msgs
  pluginlib
  ament_index_cpp
  usv_nav_msgs
  usv_interfaces
)

add_library(usv_line_follow_bt_node SHARED src/line_follow_update_action.cpp)
target_compile_definitions(usv_line_follow_bt_node PRIVATE BT_PLUGIN_EXPORT)
ament_target_dependencies(usv_line_follow_bt_node ${dependencies})
target_include_directories(usv_line_follow_bt_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_library(usv_line_follow_navigator SHARED src/follow_reference_path.cpp)
ament_target_dependencies(usv_line_follow_navigator ${dependencies})
target_include_directories(usv_line_follow_navigator PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

pluginlib_export_plugin_description_file(nav2_bt_navigator navigator_plugins.xml)

install(TARGETS usv_line_follow_bt_node usv_line_follow_navigator
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY behavior_trees DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_line_follow_geometry test/test_line_follow_geometry.cpp)
  target_include_directories(test_line_follow_geometry PUBLIC include)
endif()

ament_export_include_directories(include)
ament_export_libraries(usv_line_follow_bt_node usv_line_follow_navigator)
ament_export_dependencies(${dependencies})
ament_package()
