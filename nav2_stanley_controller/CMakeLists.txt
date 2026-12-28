cmake_minimum_required(VERSION 3.20)
project(nav2_stanley_controller)

find_package(ament_cmake REQUIRED)
find_package(angles REQUIRED)
find_package(nav2_common REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_ros_common REQUIRED)
find_package(nav2_util REQUIRED)
find_package(pluginlib REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

nav2_package()

set(library_name nav2_stanley_controller)

add_library(${library_name} SHARED
  src/parameter_handler.cpp
  src/stanley_controller.cpp
  src/stanley_controller_plugin.cpp
  src/utils.cpp
  src/visualization.cpp
)
target_include_directories(${library_name}
  PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
)
target_link_libraries(${library_name} PUBLIC
  angles::angles
  nav2_core::nav2_core
  nav2_costmap_2d::nav2_costmap_2d_core
  nav2_ros_common::nav2_ros_common
  nav2_util::nav2_util_core
  pluginlib::pluginlib
  tf2::tf2
  tf2_geometry_msgs::tf2_geometry_msgs
  ${visualization_msgs_TARGETS}
)

install(TARGETS ${library_name}
  EXPORT ${library_name}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  set(ament_cmake_copyright_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_dependencies(
  angles
  nav2_core
  nav2_costmap_2d
  nav2_ros_common
  nav2_util
  pluginlib
  tf2
  tf2_geometry_msgs
  visualization_msgs
)
ament_export_targets(${library_name})

pluginlib_export_plugin_description_file(nav2_core stanley_controller_plugin.xml)

ament_package()
