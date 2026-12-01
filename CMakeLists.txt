cmake_minimum_required(VERSION 3.5)
project(trajectory_planner)

# Default to Release build if not specified
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Dependencies
find_package(ament_cmake REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(octomap REQUIRED)
find_package(global_planner REQUIRED)
find_package(map_manager REQUIRED)
find_package(tf2 REQUIRED)
find_package(rcl REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# Include directories
include_directories(
  include
  /opt/ros/humble/include
  ${map_manager_INCLUDE_DIRS}
  ${tf2_INCLUDE_DIRS}
  ${tf2_geometry_msgs_INCLUDE_DIRS}
)

# Libraries
add_library(trajectory_planner_library SHARED
  include/${PROJECT_NAME}/path_search/astarOcc.cpp
  src/polyTrajSolver.cpp
  src/polyTrajOctomap.cpp
  src/piecewiseLinearTraj.cpp
  src/bspline.cpp
  src/bsplineTraj.cpp
  src/polyTrajOccMap.cpp
)
target_link_libraries(trajectory_planner_library ${rcl_LIBRARIES} ${rclcpp_LIBRARIES} ${map_manager_LIBRARIES})
ament_target_dependencies(trajectory_planner_library rclcpp std_msgs sensor_msgs octomap global_planner map_manager rcl tf2 tf2_geometry_msgs)


# message("Path: ${PROJECT_SOURCE_DIR}/include/${PROJECT_NAME}/third_party/lib/x86/libosqp.so")
if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64")
  message("Detected x86_64 architecture.")
  target_link_libraries(trajectory_planner_library
    ${PROJECT_SOURCE_DIR}/include/${PROJECT_NAME}/third_party/lib/x86/libosqp.so
    ${PROJECT_SOURCE_DIR}/include/${PROJECT_NAME}/third_party/lib/x86/libOsqpEigen.so.0.7.0
  )
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "arm")
  message("Detected ARM architecture.")
  target_link_libraries(trajectory_planner_library
    ${PROJECT_SOURCE_DIR}/include/${PROJECT_NAME}/third_party/lib/ARM/libosqp.so
    ${PROJECT_SOURCE_DIR}/include/${PROJECT_NAME}/third_party/lib/ARM/libOsqpEigen.so.0.8.0
  )
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
  message("Detected ARM64 architecture.")
  target_link_libraries(trajectory_planner_library
    ${PROJECT_SOURCE_DIR}/include/${PROJECT_NAME}/third_party/lib/ARM/libosqp.so
    ${PROJECT_SOURCE_DIR}/include/${PROJECT_NAME}/third_party/lib/ARM/libOsqpEigen.so.0.8.0
  )
else()
  message("Unknown architecture: ${CMAKE_SYSTEM_PROCESSOR}")
endif()

# Executables
add_executable(poly_RRT_node src/poly_RRT_node.cpp)
ament_target_dependencies(poly_RRT_node
  rclcpp
  std_msgs
  sensor_msgs
  nav_msgs
  octomap
  tf2
  tf2_geometry_msgs
  global_planner
  map_manager
)
target_link_libraries(poly_RRT_node 
  ${rclcpp_LIBRARIES}
  ${map_manager_LIBRARIES}
  ${tf2_LIBRARIES}
  ${octomap_LIBRARIES}
  trajectory_planner_library)

add_executable(poly_RRTStar_node src/poly_RRTStar_node.cpp)
ament_target_dependencies(poly_RRTStar_node
  rclcpp
  std_msgs
  sensor_msgs
  nav_msgs
  octomap
  tf2
  tf2_geometry_msgs
  global_planner
  map_manager
)
target_link_libraries(poly_RRTStar_node 
  ${rclcpp_LIBRARIES}
  ${map_manager_LIBRARIES}
  ${tf2_LIBRARIES}
  ${octomap_LIBRARIES}
  trajectory_planner_library)

add_executable(poly_RRT_goal_node src/poly_RRT_goal_node.cpp)
ament_target_dependencies(poly_RRT_goal_node
  rclcpp
  std_msgs
  sensor_msgs
  nav_msgs
  octomap
  tf2
  tf2_geometry_msgs
  global_planner
  map_manager
)
target_link_libraries(poly_RRT_goal_node 
  ${rclcpp_LIBRARIES}
  ${map_manager_LIBRARIES}
  ${tf2_LIBRARIES}
  ${octomap_LIBRARIES}
  trajectory_planner_library)

add_executable(poly_RRTStar_goal_node src/poly_RRTStar_goal_node.cpp)
ament_target_dependencies(poly_RRTStar_goal_node 
  rclcpp
  std_msgs
  sensor_msgs
  nav_msgs
  octomap
  tf2
  tf2_geometry_msgs
  global_planner
  map_manager
)
target_link_libraries(poly_RRTStar_goal_node 
  ${rclcpp_LIBRARIES}
  ${map_manager_LIBRARIES}
  ${tf2_LIBRARIES}
  ${octomap_LIBRARIES}
  trajectory_planner_library)

add_executable(bspline_node src/bspline_node.cpp)
ament_target_dependencies(bspline_node
  rclcpp
  std_msgs
  sensor_msgs
  nav_msgs
  octomap
  tf2
  tf2_geometry_msgs
  global_planner
  map_manager
)
target_link_libraries(bspline_node 
  ${rclcpp_LIBRARIES}
  ${map_manager_LIBRARIES}
  ${tf2_LIBRARIES}
  ${octomap_LIBRARIES}
  trajectory_planner_library)

# Installation
install(TARGETS
  poly_RRT_node
  poly_RRTStar_node
  poly_RRT_goal_node
  poly_RRTStar_goal_node
  bspline_node
  trajectory_planner_library
  EXPORT export_trajectory_planner
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/${PROJECT_NAME}
  DESTINATION include/)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/)

install(DIRECTORY cfg/
  DESTINATION share/${PROJECT_NAME}/cfg
)

install(DIRECTORY rviz/
  DESTINATION share/${PROJECT_NAME}/rviz
)

ament_export_include_directories(include)
ament_export_libraries(trajectory_planner_library)
ament_package()

## might need this export LD_LIBRARY_PATH=/home/xtechlabrobot/ROS2/ros2_ws/src/Universal_Robotics/trajectory_planner/include/trajectory_planner/third_party/lib/x86:$LD_LIBRARY_PATH

