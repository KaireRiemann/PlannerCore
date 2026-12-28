cmake_minimum_required(VERSION 3.16)
project(forest_field LANGUAGES CXX)
enable_testing()
find_package(Eigen3 REQUIRED)
set(DIFF_CORRIDOR_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../../../../../w/src/DiffCorridorX"
    CACHE PATH "DiffCorridorX checkout with Atlas")
if(NOT EXISTS "${DIFF_CORRIDOR_ROOT}/include/DiffCorridorAtlas.hpp")
    message(FATAL_ERROR "Set DIFF_CORRIDOR_ROOT to the DiffCorridorX source directory")
endif()
set(MAPPING_ROS OFF CACHE BOOL "" FORCE)
add_subdirectory(../../../boundary_mapping mapping)
set(search_source ../../src/frontend/search/local_route.cpp ../../src/frontend/channel/diversity.cpp)
set_source_files_properties(${search_source} PROPERTIES COMPILE_OPTIONS -ffunction-sections)
add_library(forest_solver STATIC curvature/woodbury.cpp frontend/guide.cpp curvature/inverse.cpp
    certification/schedule.cpp core/solve.cpp core/prepare.cpp geometry/field.cpp routing/graph.cpp routing/atlas.cpp
    refinement/mesh.cpp refinement/handoff.cpp routing/neighborhood.cpp routing/turning.cpp ${search_source})
target_compile_features(forest_solver PUBLIC cxx_std_17)
target_include_directories(forest_solver PUBLIC . ../../include ../../src ../../../boundary_mapping/mapping)
target_include_directories(forest_solver SYSTEM PUBLIC "${DIFF_CORRIDOR_ROOT}/include")
target_compile_options(forest_solver PUBLIC -fno-fast-math -Wall -Wextra -Wpedantic)
target_link_libraries(forest_solver PUBLIC boundary_core Eigen3::Eigen)
add_executable(forest_field runtime/ablation.cpp runtime/main.cpp runtime/quality.cpp io/replay.cpp)
target_link_libraries(forest_field PRIVATE forest_solver)
add_executable(field_contract checks/contract.cpp)
target_link_libraries(field_contract PRIVATE forest_solver)
add_test(NAME field_contract COMMAND field_contract)
add_executable(field_numerics checks/third.cpp)
target_link_libraries(field_numerics PRIVATE forest_solver)
add_test(NAME field_numerics COMMAND field_numerics)

# 只链接所需搜索入口。在线 local_route.cpp 同时定义的走廊膨胀函数不可带入原生程序。
add_library(forest_replay STATIC runtime/experiment.cpp runtime/polish.cpp runtime/quality.cpp io/replay.cpp)
target_link_libraries(forest_replay PUBLIC forest_solver)
add_executable(forest_native runtime/native.cpp)
add_executable(forest_compare runtime/control.cpp runtime/ciri.cpp)
add_executable(forest_updates runtime/updates.cpp streaming/session.cpp)
foreach(target IN ITEMS forest_native forest_compare forest_updates)
    target_link_libraries(${target} PRIVATE forest_replay)
    target_link_options(${target} PRIVATE -Wl,--gc-sections)
endforeach()

add_test(NAME native_link_check COMMAND ${CMAKE_COMMAND}
    -DNM=${CMAKE_NM} -DNATIVE=$<TARGET_FILE:forest_native> -DUPDATES=$<TARGET_FILE:forest_updates>
    -DGLOBAL_PLANNER=$<TARGET_FILE:forest_global>
    -DEDGES=$<TARGET_FILE:forest_edges> -DCHOICES=$<TARGET_FILE:forest_choices> -DROLLING=$<TARGET_FILE:forest_rolling>
    -DCONTROL=$<TARGET_FILE:forest_compare> -P ${CMAKE_CURRENT_SOURCE_DIR}/checks/isolation.cmake)

add_executable(field_mesh checks/mesh.cpp)
target_link_libraries(field_mesh PRIVATE forest_solver)
add_test(NAME field_mesh COMMAND field_mesh)

add_executable(forest_global runtime/global.cpp)
target_link_libraries(forest_global PRIVATE forest_replay)
target_link_options(forest_global PRIVATE -Wl,--gc-sections)

add_executable(forest_overlap runtime/overlap.cpp runtime/ciri.cpp)
target_link_libraries(forest_overlap PRIVATE forest_replay)

add_executable(forest_edges runtime/fifth/edges.cpp)
target_link_libraries(forest_edges PRIVATE forest_replay)
target_link_options(forest_edges PRIVATE -Wl,--gc-sections)

add_executable(forest_choices runtime/fifth/static.cpp)
target_link_libraries(forest_choices PRIVATE forest_replay)
target_link_options(forest_choices PRIVATE -Wl,--gc-sections)

add_executable(field_handoff checks/handoff.cpp)
target_link_libraries(field_handoff PRIVATE forest_solver)
add_test(NAME field_handoff COMMAND field_handoff)

add_executable(forest_rolling runtime/fifth/rolling.cpp streaming/session.cpp)
target_link_libraries(forest_rolling PRIVATE forest_replay)
target_link_options(forest_rolling PRIVATE -Wl,--gc-sections)
