# Copyright (c) 2026 Siyuan Wang
# SPDX-License-Identifier: LicenseRef-MITNC-1.1
# Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

cmake_minimum_required(VERSION 3.10)
project(pi_simulation LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

find_package(Eigen3 REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(YAMLCPP REQUIRED yaml-cpp)

set(REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../..")

add_library(hightorque_policy_core SHARED
  "${REPO_ROOT}/common/src/reset_trajectory.cpp"
  "${REPO_ROOT}/apps/locomotion/src/policy.cpp"
  c_api/policy_core_c_api.cpp
)

target_include_directories(hightorque_policy_core PUBLIC
  "${REPO_ROOT}/common/include"
  "${REPO_ROOT}/apps/locomotion/include"
  "${CMAKE_CURRENT_SOURCE_DIR}/c_api"
  ${EIGEN3_INCLUDE_DIRS}
  ${YAMLCPP_INCLUDE_DIRS}
)

target_link_libraries(hightorque_policy_core PUBLIC ${YAMLCPP_LIBRARIES})
target_compile_options(hightorque_policy_core PRIVATE -Wall -Wextra)

add_executable(test_policy_core tests/test_policy_core.cpp)
target_link_libraries(test_policy_core PRIVATE hightorque_policy_core)
target_compile_options(test_policy_core PRIVATE -Wall -Wextra)

# Shared C++ BeyondMimicCore library for MuJoCo motion-tracking Sim2Sim
add_library(hightorque_beyondmimic_core SHARED
  c_api/beyondmimic_core_c_api.cpp
  "${REPO_ROOT}/apps/beyondmimic/src/policy.cpp"
  "${REPO_ROOT}/common/src/udp_transport.cpp"
)
target_include_directories(hightorque_beyondmimic_core PUBLIC
  "${CMAKE_CURRENT_SOURCE_DIR}/c_api"
  "${REPO_ROOT}/apps/beyondmimic/include"
  "${REPO_ROOT}/common/include"
  ${EIGEN3_INCLUDE_DIRS}
  ${YAMLCPP_INCLUDE_DIRS}
)
target_link_libraries(hightorque_beyondmimic_core PRIVATE ${YAMLCPP_LIBRARIES})
target_compile_options(hightorque_beyondmimic_core PRIVATE -Wall -Wextra)
