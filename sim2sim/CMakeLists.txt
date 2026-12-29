cmake_minimum_required(VERSION 3.10)
project(hightorque_sim2sim LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

find_package(Eigen3 REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(YAMLCPP REQUIRED yaml-cpp)

set(PKG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../src/hightorque_rl_inference")

add_library(hightorque_policy_core SHARED
  "${PKG_DIR}/src/policy_core.cpp"
  "${PKG_DIR}/src/policy_core_c_api.cpp"
)

target_include_directories(hightorque_policy_core PUBLIC
  "${PKG_DIR}/include"
  ${EIGEN3_INCLUDE_DIRS}
  ${YAMLCPP_INCLUDE_DIRS}
)

target_link_libraries(hightorque_policy_core PUBLIC
  ${YAMLCPP_LIBRARIES}
)

target_compile_options(hightorque_policy_core PRIVATE -Wall -Wextra)

add_executable(test_policy_core
  tests/test_policy_core.cpp
)

target_link_libraries(test_policy_core PRIVATE
  hightorque_policy_core
)

target_compile_options(test_policy_core PRIVATE -Wall -Wextra)
