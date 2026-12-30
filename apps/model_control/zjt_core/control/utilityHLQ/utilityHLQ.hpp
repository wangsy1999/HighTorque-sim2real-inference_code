// Copyright (c) 2026 Jintao Zhang
// Author: Jintao Zhang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

// control/utilityHLQ/utilityHLQ.hpp
//
// 轨迹插值与接触力估计工具。

#ifndef UTILITYHLQ_HPP
#define UTILITYHLQ_HPP

#include <Eigen/Dense>

namespace utilityHLQ
{

    Eigen::Matrix3d RPY2ROT(double rollIn, double pitchIn, double yawIn);
    Eigen::VectorXd RPY2QUAT(double rollIn, double pitchIn, double yawIn);
    constexpr double PI_H = 3.1415926;

    template <typename T>
    inline T bound(T value, T max_value, T min_value)
    {
        if (value > max_value)
            return max_value;
        if (value < min_value)
            return min_value;
        return value;
    }

    // 一阶低通：对象内部保存上一次滤波值。
    // alpha 是历史权重，0 表示直通，越接近 1 越平滑。
    template <typename T>
    class Filter
    {
    public:
        Filter() = default;
        explicit Filter(const T &initial) : state_(initial) {}

        T lowpass(const T &input, double alpha)
        {
            state_ = (1.0 - alpha) * input + alpha * state_;
            return state_;
        }

    private:
        T state_{};
    };

    // 三位置插值：
    //   pos0 -> pos1 (t1) -> pos2
    //   resultPVA(i,0/1/2) = position / velocity / acceleration
    //   column 选择矩阵的哪一列
    void cubicSplineInterpolationMulti(
        Eigen::MatrixXd &pos0,
        const double t0,
        Eigen::MatrixXd pos1,
        const double t1,
        Eigen::MatrixXd &pos2,
        const double t2,
        const double t,
        Eigen::MatrixXd &resultPVA,
        const int column);

} // namespace utilityHLQ

#endif // UTILITYHLQ_HPP
