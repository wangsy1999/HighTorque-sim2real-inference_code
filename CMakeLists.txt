# Copyright (c) 2026 Siyuan Wang
# SPDX-License-Identifier: LicenseRef-MITNC-1.1
# Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE
# ================================================================================
# HighTorque Mini Pi Sim2Real Deployment (g1_deploy-aligned, zero-ROS pure CMake)
# ================================================================================

cmake_minimum_required(VERSION 3.16)
project(pi_deploy LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(Eigen3 REQUIRED)
find_package(Threads REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(YAMLCPP REQUIRED yaml-cpp)

if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64|arm")
  set(_DEFAULT_RKNN ON)
else()
  set(_DEFAULT_RKNN OFF)
endif()
option(ENABLE_RKNN "Link RKNN NPU runtime (librknnrt) for ARM64 RK3588" ${_DEFAULT_RKNN})
option(BUILD_TESTING "Build offline C++ hardware, policy & runtime unit tests" ON)

set(REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}")

# 1. Core utilities (zero hardware dependency)
add_library(pi_common_core STATIC
  common/src/sys_utils.cpp
  common/src/udp_transport.cpp
  common/src/joint_map.cpp
  common/src/reset_trajectory.cpp
  common/src/rknn_policy_backend.cpp
)
target_include_directories(pi_common_core PUBLIC
  ${REPO_ROOT}/common/include
  ${YAMLCPP_INCLUDE_DIRS}
)
target_link_libraries(pi_common_core PUBLIC ${YAMLCPP_LIBRARIES} Threads::Threads)
target_compile_options(pi_common_core PRIVATE -Wall -Wextra)

if(ENABLE_RKNN)
  target_compile_definitions(pi_common_core PRIVATE PLATFORM_ARM)
  target_include_directories(pi_common_core PRIVATE ${REPO_ROOT}/hardware/include/rknn)
  target_link_directories(pi_common_core PUBLIC ${REPO_ROOT}/hardware/lib)
  target_link_libraries(pi_common_core PUBLIC rknnrt)
  message(STATUS "RKNN NPU runtime ENABLED (-DPLATFORM_ARM, linking librknnrt)")
else()
  message(STATUS "RKNN NPU runtime DISABLED (host x86_64 build)")
endif()

# 2. Mini Pi native Linux hardware drivers
add_library(hightorque_hw STATIC
  hardware/src/crc.cpp
  hardware/src/serial_port.cpp
  hardware/src/motor_protocol.cpp
  hardware/src/motor_driver.cpp
  hardware/src/yesense_imu.cpp
  hardware/src/joystick_input.cpp
  hardware/src/power_bms.cpp
  hardware/src/oled_display.cpp
)
target_include_directories(hightorque_hw PUBLIC ${REPO_ROOT}/hardware/include ${YAMLCPP_INCLUDE_DIRS})
target_link_libraries(hightorque_hw PUBLIC pi_common_core ${YAMLCPP_LIBRARIES} Threads::Threads)

# 3. Shared robot runtime adapters (reusable across any Mini Pi policy app)
add_library(pi_common STATIC
  common/src/control_input.cpp
  common/src/imu_feed.cpp
  common/src/motor_servo.cpp
)
target_link_libraries(pi_common PUBLIC pi_common_core hightorque_hw Threads::Threads)
target_compile_options(pi_common PRIVATE -Wall -Wextra)

# 4. Locomotion app (aligned with g1_deploy/apps/dwaq)
add_library(pi_locomotion_lib STATIC
  apps/locomotion/src/options.cpp
  apps/locomotion/src/policy.cpp
  apps/locomotion/src/controller.cpp
)
target_include_directories(pi_locomotion_lib PUBLIC
  ${REPO_ROOT}/apps/locomotion/include
  ${EIGEN3_INCLUDE_DIRS}
)
target_link_libraries(pi_locomotion_lib PUBLIC pi_common Threads::Threads)
target_compile_definitions(pi_locomotion_lib PRIVATE
  PI_LOCOMOTION_DEFAULT_CONFIG="${REPO_ROOT}/apps/locomotion/config/pi_locomotion.json"
)
target_compile_options(pi_locomotion_lib PRIVATE -Wall -Wextra)

add_executable(pi_locomotion apps/locomotion/src/main.cpp)
target_link_libraries(pi_locomotion PRIVATE pi_locomotion_lib)
target_compile_options(pi_locomotion PRIVATE -Wall -Wextra)

# 4b. Non-RL Model Control app (FK/QP-IK, StateEstimation, LIPM/DCM Walk, Wrench QP, WBC-QP)
add_subdirectory(apps/model_control/zjt_core)

add_library(pi_model_control_lib STATIC
  apps/model_control/src/options.cpp
  apps/model_control/src/config.cpp
  apps/model_control/src/controller.cpp
)
target_include_directories(pi_model_control_lib PUBLIC
  ${REPO_ROOT}/apps/model_control/include
  ${EIGEN3_INCLUDE_DIRS}
)
target_link_libraries(pi_model_control_lib PUBLIC
  pi_common
  zjt_pi_control_core
  Threads::Threads
)
target_compile_definitions(pi_model_control_lib PRIVATE
  PI_MODEL_CONTROL_DEFAULT_CONFIG="${REPO_ROOT}/apps/model_control/config/pi_model_control.json"
)
target_compile_options(pi_model_control_lib PRIVATE -Wall -Wextra)

add_executable(pi_model_control apps/model_control/src/main.cpp)
target_link_libraries(pi_model_control PRIVATE pi_model_control_lib)
target_compile_options(pi_model_control PRIVATE -Wall -Wextra)

# 5. Resident Mini Pi base daemon
add_executable(pi_base
  apps/base/src/main.cpp
  apps/base/src/readonly_motor_monitor.cpp
)
target_include_directories(pi_base PRIVATE ${REPO_ROOT}/apps/base/include)
target_link_libraries(pi_base PRIVATE pi_common_core hightorque_hw Threads::Threads)
target_compile_options(pi_base PRIVATE -Wall -Wextra)

# 6. Offline C++ unit tests
if(BUILD_TESTING)
  enable_testing()

  add_executable(test_hardware_protocols tests/test_hardware_protocols.cpp)
  target_link_libraries(test_hardware_protocols PRIVATE pi_locomotion_lib)
  target_compile_options(test_hardware_protocols PRIVATE -Wall -Wextra)
  add_test(NAME test_hardware_protocols COMMAND test_hardware_protocols WORKING_DIRECTORY ${REPO_ROOT})

  add_executable(test_runtime_components tests/test_runtime_components.cpp)
  target_link_libraries(test_runtime_components PRIVATE pi_locomotion_lib)
  target_compile_options(test_runtime_components PRIVATE -Wall -Wextra)
  add_test(NAME test_runtime_components COMMAND test_runtime_components WORKING_DIRECTORY ${REPO_ROOT})

  add_executable(test_model_control tests/test_model_control.cpp)
  target_link_libraries(test_model_control PRIVATE pi_model_control_lib)
  target_compile_options(test_model_control PRIVATE -Wall -Wextra)
  add_test(NAME test_model_control COMMAND test_model_control WORKING_DIRECTORY ${REPO_ROOT})
endif()
