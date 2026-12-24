add_library(offline_backend INTERFACE)
target_include_directories(offline_backend INTERFACE
  "${CMAKE_CURRENT_LIST_DIR}/../src" "${CMAKE_CURRENT_LIST_DIR}/../include")
target_link_libraries(offline_backend INTERFACE Eigen3::Eigen)
target_compile_features(offline_backend INTERFACE cxx_std_17)

foreach(degree IN ITEMS 5 7)
  set(target planner_replay_${degree})
  add_executable(${target} "${CMAKE_CURRENT_LIST_DIR}/../apps/offline_replay.cpp")
  target_compile_definitions(${target} PRIVATE BACKEND_DEGREE=${degree})
  target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
  target_link_libraries(${target} PRIVATE offline_backend)
endforeach()
