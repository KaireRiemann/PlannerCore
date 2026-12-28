cmake_minimum_required(VERSION 3.14)
project(boundary_mapping LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(SQLite3 REQUIRED)
find_package(Eigen3 REQUIRED)
option(MAPPING_DISABLE_SIMD "Use scalar block traversal on all CPUs" OFF)
option(MAPPING_ROS "Build ROS1 adapter and bag replay" ON)
if(MAPPING_ROS)
  find_package(catkin REQUIRED COMPONENTS livox_ros_driver2 roscpp rosbag nav_msgs sensor_msgs message_filters geometry_msgs visualization_msgs tf2_ros)
  catkin_package(INCLUDE_DIRS include LIBRARIES boundary_ros boundary_core DEPENDS EIGEN3)
endif()
add_library(boundary_core SHARED
  mapping/map_manager/frontier_session.cpp
  mapping/map_manager/map_view.cpp
  mapping/geometry/polytope.cpp
  mapping/geometry/inscribed_ellipsoid.cpp
  mapping/geometry/collision.cpp
  mapping/corridor/box_corridor.cpp
  mapping/observation_manager/angular/coverage.cpp
  mapping/frontier_manager/evaluation/assessment.cpp
  mapping/observation_manager/observation_manager.cpp
  mapping/fine_obstacle_map/fine_map.cpp
  mapping/local_probability_map/rolling_buffer.cpp
  mapping/local_probability_map/raycast.cpp
  mapping/local_probability_map/hierarchical_raycast.cpp
  mapping/local_probability_map/simd_raycast.cpp
  mapping/global_history_map/view_codec.cpp
  mapping/global_history_map/view_store.cpp
  mapping/global_history_map/boundary_codec.cpp
  mapping/global_history_map/block_cache.cpp
  mapping/global_history_map/history_storage.cpp
  mapping/frontier_manager/frontier_extractor.cpp
  mapping/frontier_manager/frontier_index.cpp
  mapping/frontier_manager/frontier_task.cpp
  mapping/map_manager/map_manager.cpp
  mapping/map_manager/map_sliding.cpp
  mapping/map_manager/map_query.cpp)
if(MAPPING_DISABLE_SIMD)
  target_compile_definitions(boundary_core PRIVATE MAPPING_DISABLE_SIMD)
endif()
target_include_directories(boundary_core PUBLIC include PRIVATE mapping)
target_link_libraries(boundary_core PUBLIC Eigen3::Eigen PRIVATE SQLite::SQLite3)
target_compile_options(boundary_core PRIVATE -Wall -Wextra -Wpedantic)
if(MAPPING_ROS)
  add_library(boundary_ros SHARED io/ros1/cloud_callback.cpp io/ros1/beam_monitor.cpp)
  add_dependencies(boundary_ros ${catkin_EXPORTED_TARGETS})
  target_include_directories(boundary_ros PRIVATE mapping ${catkin_INCLUDE_DIRS})
  target_link_libraries(boundary_ros PUBLIC boundary_core PRIVATE ${catkin_LIBRARIES})
  add_executable(mapping_node apps/mapping_node.cpp)
  target_include_directories(mapping_node PRIVATE ${catkin_INCLUDE_DIRS})
  target_link_libraries(mapping_node PRIVATE boundary_ros ${catkin_LIBRARIES})
  add_executable(mapping_replay mapping_replay.cpp)
  target_include_directories(mapping_replay PRIVATE . mapping ${catkin_INCLUDE_DIRS})
  target_link_libraries(mapping_replay PRIVATE boundary_core ${catkin_LIBRARIES})
  install(TARGETS boundary_core boundary_ros LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION})
  install(DIRECTORY include/${PROJECT_NAME}/ DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})
  install(TARGETS mapping_node mapping_replay RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
  install(DIRECTORY launch config DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
  set(MARSIM_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../../../ripneon_ws/vendor/marsim_render" CACHE PATH "MARSIM renderer source")
  if(EXISTS "${MARSIM_ROOT}/src/marsim_render.cpp")
    add_subdirectory(simulation)
    catkin_install_python(PROGRAMS simulation/forest_control.py DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
  else()
    message(STATUS "Live forest simulation disabled. Set MARSIM_ROOT to the renderer source to enable it.")
  endif()
endif()
enable_testing()
# 各规模组需在独立进程中测量峰值，避免共用上一组的高水位。
add_executable(frontier_scale EXCLUDE_FROM_ALL tests/frontier_scale.cpp)
target_include_directories(frontier_scale PRIVATE mapping)
target_link_libraries(frontier_scale PRIVATE boundary_core)
add_executable(history_check tests/history_check.cpp)
add_executable(mapper_check tests/mapper_check.cpp)
add_executable(observation_check tests/observation_check.cpp)
add_executable(hierarchical_check tests/hierarchical_check.cpp)
add_executable(ray_updates_check tests/ray_updates_check.cpp)
add_executable(refill_check tests/refill_check.cpp)
add_executable(beam_check tests/beam_check.cpp)
add_executable(map_view_check tests/map_view_check.cpp)
add_executable(view_store_check tests/view_store_check.cpp)
add_executable(frontier_session_check tests/frontier_session_check.cpp)
foreach(test_name frontier_session_check view_store_check map_view_check beam_check history_check mapper_check observation_check hierarchical_check ray_updates_check refill_check)
  target_include_directories(${test_name} PRIVATE mapping)
  target_link_libraries(${test_name} PRIVATE boundary_core SQLite::SQLite3)
  add_test(NAME ${test_name} COMMAND ${test_name})
endforeach()

if(CATKIN_ENABLE_TESTING)
  add_library(mapping_line_scene STATIC tests/fixtures/line_scene.cpp)
  target_include_directories(mapping_line_scene PUBLIC tests/fixtures PRIVATE mapping)
  target_link_libraries(mapping_line_scene PUBLIC boundary_core PRIVATE SQLite::SQLite3)
endif()
