# Copyright (c) 2026 Jintao Zhang
# Author: Jintao Zhang
# SPDX-License-Identifier: LicenseRef-MITNC-1.1
# Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

# Non-RL model-based bipedal control core (FK/QP-IK, StateEstimation, LIPM/DCM Walk, Wrench QP, WBC-QP)

add_library(zjt_pi_control_core STATIC
  api/zjt_pi_api.cpp
  api/zjt_pi_runtime.cpp
  control/control_loop.cpp
  control/walking_gait/walking_gait.cpp
  control/trajectory/trajectory.cpp
  control/trajectory/StateEstimation/state_estimation.cpp
  control/trajectory/FootPlacement/footplacement.cpp
  control/utilityHLQ/utilityHLQ.cpp
  control/torque/torque.cpp
  control/pi_opt/kinematics/fn_kinematics_trans.cpp
  control/pi_opt/dynamics/wbcAPI.cpp
  control/pi_opt/dynamics/WBCQP/zjtwbcQPbased.cpp
  control/pi_opt/wrenchassign/fn_torso_trans.cpp
  control/pi_opt/wrenchassign/torsoQP/torsoQPform.cpp
  control/pi_opt/kinematics/IKQP/IkQPform.cpp
  thirdparty/QP_solver/hlqGeneralQPForm.cpp
  thirdparty/QP_solver/QP_Pierre/QuadProg.cpp
  thirdparty/QP_solver/QP_Pierre/solve.QP.c
  thirdparty/QP_solver/QP_Pierre/solve.QP.compact.c
  thirdparty/QP_solver/QP_Pierre/util.c
  thirdparty/QP_solver/QP_Pierre/f2c/aind.c
  thirdparty/QP_solver/QP_Pierre/f2c/daxpy.c
  thirdparty/QP_solver/QP_Pierre/f2c/ddot.c
  thirdparty/QP_solver/QP_Pierre/f2c/dpofa.c
  thirdparty/QP_solver/QP_Pierre/f2c/dscal.c
  thirdparty/QP_solver/QP_Pierre/f2c/f2c_lite.c
)

target_include_directories(zjt_pi_control_core PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}
  ${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/QP_solver
  ${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/QP_solver/QP_Pierre
)

target_include_directories(zjt_pi_control_core SYSTEM PUBLIC
  ${EIGEN3_INCLUDE_DIRS}
)

target_compile_definitions(zjt_pi_control_core PUBLIC
  ZJT_PI_DEFAULT_URDF="${CMAKE_CURRENT_SOURCE_DIR}/control/pi_opt/Pi_S_12L0A0G0H0W_261103.urdf"
)

set(PINOCCHIO_LOCAL "${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/pinocchio")

# Header-only Pinocchio 3.4.0 + Boost.PropertyTree URDF loader:
# zero external .so dependencies across both x86_64 and ARM64 (RK3588).
target_include_directories(zjt_pi_control_core SYSTEM PUBLIC
  ${PINOCCHIO_LOCAL}/include
)
target_link_libraries(zjt_pi_control_core PUBLIC
  Threads::Threads
)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(zjt_pi_control_core PRIVATE
    -Wno-unknown-pragmas
    -Wno-unused-variable
    -Wno-unused-parameter
    -Wno-sign-compare
  )
endif()
