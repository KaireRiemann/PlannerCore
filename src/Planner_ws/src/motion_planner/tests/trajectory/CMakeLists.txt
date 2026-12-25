cmake_minimum_required(VERSION 3.14)
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  project(nubs_checks LANGUAGES CXX)
  find_package(Eigen3 REQUIRED)
  enable_testing()
endif()

# 强制实例化偶数次轨迹，只有命中次数约束才算通过，避免缺失依赖造成假阳性。
try_compile(NUBS_EVEN_DEGREE_ACCEPTED
  "${CMAKE_CURRENT_BINARY_DIR}/degree_contract"
  "${CMAKE_CURRENT_SOURCE_DIR}/reject_even.cpp"
  CMAKE_FLAGS "-DINCLUDE_DIRECTORIES:STRING=${CMAKE_CURRENT_SOURCE_DIR}/../../include"
  LINK_LIBRARIES Eigen3::Eigen
  CXX_STANDARD 17
  OUTPUT_VARIABLE degree_diagnostic)
if(NUBS_EVEN_DEGREE_ACCEPTED OR NOT degree_diagnostic MATCHES "NUBS requires a positive odd degree")
  message(FATAL_ERROR "Expected the NUBS odd-degree constraint to reject degree 4.
${degree_diagnostic}")
endif()

set(NUBS_REFERENCE_INCLUDE "" CACHE PATH "Optional upstream include directory containing nubs/compact.hpp")
foreach(degree IN ITEMS 5 7)
  set(target nubs_check_${degree})
  add_executable(${target} check.cpp)
  target_include_directories(${target} PRIVATE ../../include)
  target_compile_features(${target} PRIVATE cxx_std_17)
  target_compile_definitions(${target} PRIVATE NUBS_DEGREE=${degree})
  target_link_libraries(${target} PRIVATE Eigen3::Eigen)
  target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME ${target} COMMAND ${target})

  set(hessian nubs_hessian_${degree})
  add_executable(${hessian} hessian.cpp)
  target_include_directories(${hessian} PRIVATE ../../include)
  target_compile_features(${hessian} PRIVATE cxx_std_17)
  target_compile_definitions(${hessian} PRIVATE NUBS_DEGREE=${degree})
  target_link_libraries(${hessian} PRIVATE Eigen3::Eigen)
  target_compile_options(${hessian} PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME ${hessian} COMMAND ${hessian})

  set(joint nubs_joint_${degree})
  add_executable(${joint} joint.cpp)
  target_include_directories(${joint} PRIVATE ../../include)
  target_compile_features(${joint} PRIVATE cxx_std_17)
  target_compile_definitions(${joint} PRIVATE NUBS_DEGREE=${degree})
  target_link_libraries(${joint} PRIVATE Eigen3::Eigen)
  target_compile_options(${joint} PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME ${joint} COMMAND ${joint})

  if(NUBS_REFERENCE_INCLUDE)
    set(target nubs_compare_${degree})
    add_executable(${target} compare.cpp)
    target_include_directories(${target} PRIVATE ../../include)
    target_include_directories(${target} SYSTEM PRIVATE "${NUBS_REFERENCE_INCLUDE}")
    target_compile_features(${target} PRIVATE cxx_std_17)
    target_compile_definitions(${target} PRIVATE NUBS_DEGREE=${degree})
    target_link_libraries(${target} PRIVATE Eigen3::Eigen)
    add_test(NAME ${target} COMMAND ${target})
  endif()
endforeach()
