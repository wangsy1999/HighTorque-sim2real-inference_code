#pragma once

#ifndef ZJT_PI_FN_TORSO_TRANS_HPP
#define ZJT_PI_FN_TORSO_TRANS_HPP

#include <Eigen/Dense>

#include "control/pi_opt/wrenchassign/torsoQP/torsoQPform.hpp"

// 上身 wrench 到足端 wrench 的转换接口。
// 真正的 QP 在 torsoQP/torsoQPform.cpp 中实现。
class fn_torso_trans
{
public:
    fn_torso_trans();
    ~fn_torso_trans();

    Eigen::Matrix<double, 6, 1> wrenchopt(
        const Eigen::Matrix<double, 6, 1> &wrenchNet,
        const Eigen::Vector3d &footPosition,
        bool supportRight);

private:
    wrenchQP wrenchQP_;
};

#endif // ZJT_PI_FN_TORSO_TRANS_HPP
