cmake_minimum_required(VERSION 3.8)
project(my_robot_gui)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Enable Qt MOC/UIC processing
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTORCC ON)

# 1. Find Qt6
find_package(Qt6 REQUIRED COMPONENTS Core Widgets)

# 2. Find ROS 2 Packages
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(pluginlib REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

# 3. Create Plugin Library
add_library(${PROJECT_NAME}_panel SHARED
  src/my_robot_panel.cpp
)

# 4. Include Directories
target_include_directories(${PROJECT_NAME}_panel PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/my_robot_gui>
  $<INSTALL_INTERFACE:include>
)

# 5. Link Libraries Directly
target_link_libraries(${PROJECT_NAME}_panel PUBLIC
  Qt6::Widgets
  rviz_common::rviz_common
  ${rclcpp_LIBRARIES}
  ${pluginlib_LIBRARIES}
  ${std_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
)

# 6. Export Plugin
pluginlib_export_plugin_description_file(rviz_common plugins.xml)

# 7. Install Target & Resources
install(TARGETS ${PROJECT_NAME}_panel
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include/
)

install(FILES plugins.xml
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()