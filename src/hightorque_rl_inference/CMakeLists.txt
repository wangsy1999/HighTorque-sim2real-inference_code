# ================================================================================
# Pure CMake build for hightorque_rl_inference (ZERO ROS / catkin dependencies)
# ================================================================================

cmake_minimum_required(VERSION 3.10)
project(hightorque_rl_inference LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Eigen3 REQUIRED)
find_package(Threads REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(YAMLCPP REQUIRED yaml-cpp)

# Auto-enable RKNN NPU runtime on ARM64 (RK3588) when librknnrt is available
if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64|arm")
  set(_DEFAULT_RKNN ON)
else()
  set(_DEFAULT_RKNN OFF)
endif()
option(ENABLE_RKNN "Link RKNN NPU runtime (librknnrt) for ARM64 RK3588" ${_DEFAULT_RKNN})
option(BUILD_TESTING "Build offline C++ protocol & PolicyCore unit tests" ON)

# 1. Pure C++ PolicyCore library (shared with sim2sim)
add_library(hightorque_policy_core STATIC
  src/policy_core.cpp
)
target_include_directories(hightorque_policy_core PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${EIGEN3_INCLUDE_DIRS}
  ${YAMLCPP_INCLUDE_DIRS}
)
target_link_libraries(hightorque_policy_core PUBLIC
  ${YAMLCPP_LIBRARIES}
)

# 2. Native Linux hardware drivers (motor bus, Yesense IMU, joystick, SocketCAN BMS, OLED)
add_library(hightorque_hardware STATIC
  src/hardware/crc.cpp
  src/hardware/serial_port.cpp
  src/hardware/motor_driver.cpp
  src/hardware/yesense_imu.cpp
  src/hardware/joystick_input.cpp
  src/hardware/power_bms.cpp
  src/hardware/oled_display.cpp
)
target_include_directories(hightorque_hardware PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${YAMLCPP_INCLUDE_DIRS}
)
target_link_libraries(hightorque_hardware PUBLIC
  ${YAMLCPP_LIBRARIES}
  Threads::Threads
)

# 3. Main RL inference executable
add_executable(hightorque_rl_inference
  src/hightorque_rl_inference.cpp
  src/main.cpp
)
target_link_libraries(hightorque_rl_inference PRIVATE
  hightorque_policy_core
  hightorque_hardware
  Threads::Threads
)

if(ENABLE_RKNN)
  target_compile_definitions(hightorque_rl_inference PRIVATE PLATFORM_ARM)
  target_include_directories(hightorque_rl_inference PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include/rknn
  )
  target_link_directories(hightorque_rl_inference PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/lib
  )
  target_link_libraries(hightorque_rl_inference PRIVATE rknnrt)
  message(STATUS "RKNN NPU runtime ENABLED (-DPLATFORM_ARM, linking librknnrt)")
else()
  message(STATUS "RKNN NPU runtime DISABLED (host x86_64 build; PolicyCore & hardware drivers built)")
endif()

# 4. Read-only motor state reader executable
add_executable(hightorque_state_reader
  src/state_reader_main.cpp
)
target_link_libraries(hightorque_state_reader PRIVATE
  hightorque_policy_core
  hightorque_hardware
  Threads::Threads
)

# 5. Resident robot base daemon (Power BMS + OLED + Yesense IMU + auto-yielding state reader)
add_executable(hightorque_robot_base
  src/robot_base_main.cpp
)
target_link_libraries(hightorque_robot_base PRIVATE
  hightorque_hardware
  Threads::Threads
)

# 6. Offline C++ unit tests
if(BUILD_TESTING)
  enable_testing()
  add_executable(test_hardware_protocols
    tests/test_hardware_protocols.cpp
  )
  target_link_libraries(test_hardware_protocols PRIVATE
    hightorque_policy_core
    hightorque_hardware
    Threads::Threads
  )
  add_test(
    NAME test_hardware_protocols
    COMMAND test_hardware_protocols
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../..
  )
endif()
