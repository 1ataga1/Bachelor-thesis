cmake_minimum_required(VERSION 3.22)
project(tesi_fin)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_task_constructor_core REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_ros_planning REQUIRED)
find_package(moveit_ros_move_group REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# Create component library (per rclcpp_components)
add_library(pick_and_place_component SHARED src/pick_and_place.cpp)

target_include_directories(pick_and_place_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

ament_target_dependencies(pick_and_place_component
  rclcpp
  rclcpp_components
  moveit_core
  moveit_task_constructor_core
  moveit_ros_planning_interface
  moveit_ros_planning
  moveit_ros_move_group
  geometry_msgs
  moveit_msgs
  shape_msgs
  Eigen3
  tf2_geometry_msgs
)

# Register component - questo creerà automaticamente l'eseguibile
rclcpp_components_register_node(pick_and_place_component
  PLUGIN "DualRobotPickAndPlaceNode"
  EXECUTABLE dual_robot_pick_and_place_node
)

# Install targets
install(TARGETS
  pick_and_place_component
  EXPORT pick_and_place_componentTargets
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
  INCLUDES DESTINATION include
)

# Install launch files
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/launch")
  install(
    DIRECTORY launch
    DESTINATION share/${PROJECT_NAME}
    PATTERN "setup_assistant.launch" EXCLUDE
  )
endif()

# Install config files
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES .setup_assistant DESTINATION share/${PROJECT_NAME})

# Export dependencies
ament_export_dependencies(
  rclcpp
  rclcpp_components
  moveit_core
  moveit_task_constructor_core
  moveit_ros_planning_interface
  moveit_ros_planning
  moveit_ros_move_group
  geometry_msgs
  moveit_msgs
  shape_msgs
  Eigen3
  tf2_geometry_msgs
)

ament_package()
