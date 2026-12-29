# ================================================================================
# CMakeLists.txt for hightorque_rl_inference package
# hightorque_rl_inference 功能包的 CMake 构建配置文件
# ================================================================================

cmake_minimum_required(VERSION 3.0.2)
project(hightorque_rl_inference)

add_compile_options(-std=c++17)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  std_srvs
  sensor_msgs
  geometry_msgs
  roslib
  livelybot_serial
)

find_package(Eigen3 REQUIRED)

find_package(PkgConfig REQUIRED)
pkg_check_modules(YAMLCPP REQUIRED yaml-cpp)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES ${PROJECT_NAME}
  CATKIN_DEPENDS roscpp std_msgs std_srvs sensor_msgs geometry_msgs livelybot_serial
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
  ${YAMLCPP_INCLUDE_DIRS}
)

foreach(_catkin_inc ${catkin_INCLUDE_DIRS})
  foreach(_lively_sub "livelybot_serial" "livelybot_serial/crc" "livelybot_serial/hardware")
    if(IS_DIRECTORY "${_catkin_inc}/${_lively_sub}")
      include_directories("${_catkin_inc}/${_lively_sub}")
    endif()
  endforeach()
endforeach()

add_definitions(-DPLATFORM_ARM)
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/include/rknn)
link_directories(${CMAKE_CURRENT_SOURCE_DIR}/lib)
set(INFERENCE_LIBS rknnrt)

add_library(${PROJECT_NAME}
  src/policy_core.cpp
  src/hightorque_rl_inference.cpp
)

target_link_libraries(${PROJECT_NAME}
  ${catkin_LIBRARIES}
  ${INFERENCE_LIBS}
  ${YAMLCPP_LIBRARIES}
  pthread
)

add_executable(${PROJECT_NAME}_node
  src/main.cpp
)

target_link_libraries(${PROJECT_NAME}_node
  ${PROJECT_NAME}
  ${catkin_LIBRARIES}
)

add_executable(hightorque_state_reader_node
  src/state_reader_main.cpp
)

target_link_libraries(hightorque_state_reader_node
  ${catkin_LIBRARIES}
  ${YAMLCPP_LIBRARIES}
  pthread
)

install(TARGETS ${PROJECT_NAME} ${PROJECT_NAME}_node hightorque_state_reader_node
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

# Install read-only web joint monitor and state reader supervisor scripts
catkin_install_python(PROGRAMS
  scripts/joint_monitor
  scripts/state_reader_supervisor
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../../monitor")
  install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/../../monitor/"
    DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/monitor
  )
endif()
