// Copyright (c) 2026 Jintao Zhang
// Author: Jintao Zhang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#include "utilityHLQ.hpp"

#include <algorithm>
#include <cmath>


namespace utilityHLQ
{
    namespace
    {

        void hermite(double qa, double va, double qb, double vb, double h,
                     double s, double &q, double &dq, double &ddq)
        {
            s = std::clamp(s, 0.0, 1.0);
            const double s2 = s * s;
            const double s3 = s2 * s;

            const double h00 = 2.0 * s3 - 3.0 * s2 + 1.0;
            const double h10 = s3 - 2.0 * s2 + s;
            const double h01 = -2.0 * s3 + 3.0 * s2;
            const double h11 = s3 - s2;

            const double dh00 = 6.0 * s2 - 6.0 * s;
            const double dh10 = 3.0 * s2 - 4.0 * s + 1.0;
            const double dh01 = -6.0 * s2 + 6.0 * s;
            const double dh11 = 3.0 * s2 - 2.0 * s;

            const double ddh00 = 12.0 * s - 6.0;
            const double ddh10 = 6.0 * s - 4.0;
            const double ddh01 = -12.0 * s + 6.0;
            const double ddh11 = 6.0 * s - 2.0;

            q = h00 * qa + h10 * h * va + h01 * qb + h11 * h * vb;
            dq = (dh00 / h) * qa + dh10 * va + (dh01 / h) * qb + dh11 * vb;
            ddq = (ddh00 / (h * h)) * qa + (ddh10 / h) * va + (ddh01 / (h * h)) * qb + (ddh11 / h) * vb;
        }

        void interpolateOne(double p0, double p1, double p2,
                            double t0, double t1, double t2, double t,
                            double &q, double &dq, double &ddq)
        {
            const double h1 = t1 - t0;
            const double h2 = t2 - t1;

            if (t >= t2)
            {
                q = p2;
                dq = 0.0;
                ddq = 0.0;
                return;
            }

            // 中间速度，保证两段在 t1 处二阶导连续
            const double v0 = 0.0;
            const double v2 = 0.0;
            const double num = 6.0 * ((p1 - p0) / (h1 * h1) + (p2 - p1) / (h2 * h2)) - 2.0 * v0 / h1 + 2.0 * v2 / h2;
            const double den = 4.0 / h1 + 2.0 / h2;
            const double v1 = num / den;

            if (t <= t1)
                hermite(p0, v0, p1, v1, h1, (t - t0) / h1, q, dq, ddq);
            else
                hermite(p1, v1, p2, v2, h2, (t - t1) / h2, q, dq, ddq);
        }

    } // namespace

    Eigen::Matrix3d RPY2ROT(double rollIn, double pitchIn, double yawIn)
    {
        const double sr = std::sin(rollIn);
        const double cr = std::cos(rollIn);
        const double sp = std::sin(pitchIn);
        const double cp = std::cos(pitchIn);
        const double sy = std::sin(yawIn);
        const double cy = std::cos(yawIn);

        Eigen::Matrix3d m;
        m(0, 0) = cy * cp;
        m(1, 0) = sy * cp;
        m(2, 0) = -sp;
        m(0, 1) = -sy * cr + cy * sp * sr;
        m(1, 1) = cy * cr + sy * sp * sr;
        m(2, 1) = cp * sr;
        m(0, 2) = sy * sr + cy * sp * cr;
        m(1, 2) = -cy * sr + sy * sp * cr;
        m(2, 2) = cp * cr;
        return m;
    }

    Eigen::VectorXd RPY2QUAT(double rollIn, double pitchIn, double yawIn)
    {
        Eigen::VectorXd m(4);
        const double cy = std::cos(yawIn * 0.5);
        const double sy = std::sin(yawIn * 0.5);
        const double cp = std::cos(pitchIn * 0.5);
        const double sp = std::sin(pitchIn * 0.5);
        const double cr = std::cos(rollIn * 0.5);
        const double sr = std::sin(rollIn * 0.5);

        m[3] = cy * cp * cr + sy * sp * sr;
        m[0] = cy * cp * sr - sy * sp * cr;
        m[1] = sy * cp * sr + cy * sp * cr;
        m[2] = sy * cp * cr - cy * sp * sr;
        return m;
    }

    void cubicSplineInterpolationMulti(
        Eigen::MatrixXd &pos0,
        const double t0,
        Eigen::MatrixXd pos1,
        const double t1,
        Eigen::MatrixXd &pos2,
        const double t2,
        const double t,
        Eigen::MatrixXd &resultPVA,
        const int column)
    {
        const int rows = static_cast<int>(pos0.rows());
        for (int i = 0; i < rows; ++i)
        {
            double q = 0.0, dq = 0.0, ddq = 0.0;
            interpolateOne(pos0(i, column), pos1(i, column), pos2(i, column),
                           t0, t1, t2, t, q, dq, ddq);
            resultPVA(i, 0) = q;
            resultPVA(i, 1) = dq;
            resultPVA(i, 2) = ddq;
        }
    }


} // namespace utilityHLQ
