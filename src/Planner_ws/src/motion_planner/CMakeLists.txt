cmake_minimum_required(VERSION 3.14)
project(motion_planner LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(Eigen3 REQUIRED)
find_package(Threads REQUIRED)
find_package(catkin REQUIRED COMPONENTS
  boundary_mapping geometry_msgs message_generation nav_msgs roscpp std_msgs std_srvs visualization_msgs)

add_message_files(FILES PlannerStatus.msg NavigationStatus.msg PlanningTrial.msg PlanningCycle.msg)
generate_messages(DEPENDENCIES std_msgs geometry_msgs)
catkin_package(INCLUDE_DIRS include DEPENDS EIGEN3
  CATKIN_DEPENDS boundary_mapping geometry_msgs message_runtime nav_msgs roscpp std_msgs std_srvs visualization_msgs)

include(cmake/OfflineBackend.cmake)

add_library(motion_runtime STATIC
  src/frontend/channel/diversity.cpp
  src/frontend/channel/repair.cpp
  src/frontend/search/local_route.cpp
  src/frontend/search/shortcut.cpp
  src/planning/plan.cpp
  src/planning/backup.cpp
  src/planning/suffix.cpp
  src/planning/selection.cpp
  src/planning/jerk_stop.cpp
  src/planning/continuation.cpp
  src/execution/flight.cpp
  src/execution/safety.cpp
  src/runtime/navigation.cpp)
target_include_directories(motion_runtime PUBLIC src ${boundary_mapping_INCLUDE_DIRS})
target_link_libraries(motion_runtime PUBLIC offline_backend Eigen3::Eigen Threads::Threads ${boundary_mapping_LIBRARIES})
target_compile_options(motion_runtime PRIVATE -Wall -Wextra -Wpedantic)

# 预览与离线度量不进入飞行库。
add_library(motion_preview STATIC src/frontend/preview.cpp src/simulation/forest_preview.cpp src/runtime/supervisor.cpp)
target_link_libraries(motion_preview PUBLIC motion_runtime)
add_executable(planner_node apps/planner_node.cpp src/config/ros_options.cpp src/io/ros1/planner_io.cpp)
add_dependencies(planner_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_include_directories(planner_node PRIVATE ${catkin_INCLUDE_DIRS})
target_link_libraries(planner_node PRIVATE motion_preview ${catkin_LIBRARIES})
target_compile_options(planner_node PRIVATE -Wall -Wextra -Wpedantic)
add_executable(navigation_node apps/navigation_node.cpp src/config/navigation.cpp src/io/ros1/navigation_io.cpp
  src/io/ros1/flight_scene.cpp)
add_dependencies(navigation_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_include_directories(navigation_node PRIVATE ${catkin_INCLUDE_DIRS})
target_link_libraries(navigation_node PRIVATE motion_runtime ${catkin_LIBRARIES})
target_compile_options(navigation_node PRIVATE -Wall -Wextra -Wpedantic)
install(TARGETS navigation_node planner_node planner_replay_5 planner_replay_7 RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY include/${PROJECT_NAME}/ DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})
install(DIRECTORY launch config DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

if(CATKIN_ENABLE_TESTING)
  add_subdirectory(tests/trajectory)
  add_subdirectory(tests/backend)
  add_executable(navigation_replay tests/replay/frames.cpp tests/field_benchmark/io/replay.cpp)
  target_include_directories(navigation_replay PRIVATE tests/field_benchmark ../boundary_mapping/mapping)
  target_link_libraries(navigation_replay PRIVATE motion_runtime)
  add_executable(navigation_check tests/navigation_check.cpp)
  target_link_libraries(navigation_check PRIVATE motion_runtime mapping_line_scene)
  add_test(NAME navigation_check COMMAND navigation_check)
  find_package(rostest REQUIRED)
  add_rostest(tests/runtime.test DEPENDENCIES planner_node)
  add_rostest(tests/trajectory_preview.test DEPENDENCIES planner_node)
endif()
