# ================================================================================
# CMakeLists.txt for hightorque_rl_inference package
# hightorque_rl_inference 功能包的 CMake 构建配置文件
# ================================================================================

cmake_minimum_required(VERSION 3.0.2)
project(hightorque_rl_inference)

add_compile_options(-std=c++17)

# 可选直驱模式：自动检测工作空间中是否存在 livelybot_serial（来自开源 livelybot_robot / livelybot_hardware_sdk）
option(ENABLE_LIVELYBOT_SDK "Enable direct motor control via livelybot_serial SDK (no control_box needed)" ON)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  sensor_msgs
  geometry_msgs
  roslib
)

set(LIVELYBOT_SDK_FOUND OFF)
if(ENABLE_LIVELYBOT_SDK)
  find_package(livelybot_serial QUIET)
  if(livelybot_serial_FOUND)
    message(STATUS "Found livelybot_serial: enabling direct_sdk mode (-DUSE_LIVELYBOT_SDK)")
    add_definitions(-DUSE_LIVELYBOT_SDK)
    set(LIVELYBOT_SDK_FOUND ON)
  else()
    message(WARNING "livelybot_serial not found in workspace: building ros_topic mode only. "
                    "To run without hightorque_rl_control_box, place livelybot_hardware_sdk (livelybot_serial) in catkin_ws/src.")
  endif()
endif()

find_package(Eigen3 REQUIRED)

find_package(PkgConfig REQUIRED)
pkg_check_modules(YAMLCPP REQUIRED yaml-cpp)

if(LIVELYBOT_SDK_FOUND)
  catkin_package(
    INCLUDE_DIRS include
    LIBRARIES ${PROJECT_NAME}
    CATKIN_DEPENDS roscpp std_msgs sensor_msgs geometry_msgs livelybot_serial
  )
else()
  catkin_package(
    INCLUDE_DIRS include
    LIBRARIES ${PROJECT_NAME}
    CATKIN_DEPENDS roscpp std_msgs sensor_msgs geometry_msgs
  )
endif()

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
  ${YAMLCPP_INCLUDE_DIRS}
)

if(LIVELYBOT_SDK_FOUND)
  include_directories(${livelybot_serial_INCLUDE_DIRS})
endif()

add_definitions(-DPLATFORM_ARM)
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/include/rknn)
link_directories(${CMAKE_CURRENT_SOURCE_DIR}/lib)
set(INFERENCE_LIBS rknnrt)

add_library(${PROJECT_NAME}
  src/hightorque_rl_inference.cpp
)

target_link_libraries(${PROJECT_NAME}
  ${catkin_LIBRARIES}
  ${INFERENCE_LIBS}
  ${YAMLCPP_LIBRARIES}
  pthread
)

if(LIVELYBOT_SDK_FOUND)
  target_link_libraries(${PROJECT_NAME} ${livelybot_serial_LIBRARIES})
endif()

add_executable(${PROJECT_NAME}_node
  src/main.cpp
)

target_link_libraries(${PROJECT_NAME}_node
  ${PROJECT_NAME}
  ${catkin_LIBRARIES}
)

install(TARGETS ${PROJECT_NAME} ${PROJECT_NAME}_node
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)

install(DIRECTORY launch/ config/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

# Install read-only web joint monitor script and assets
catkin_install_python(PROGRAMS
  scripts/joint_monitor
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../../monitor")
  install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/../../monitor/"
    DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/monitor
  )
endif()
