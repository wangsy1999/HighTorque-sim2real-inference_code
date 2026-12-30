// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#include "pi_common/reset_trajectory.h"

#include <algorithm>
#include <cmath>

namespace pi_common
{

double JointResetTrajectory::smoothstep(double u)
{
    if (u <= 0.0) return 0.0;
    if (u >= 1.0) return 1.0;
    return u * u * (3.0 - 2.0 * u);
}

void JointResetTrajectory::configure(int numJoints, double defaultDurationSec)
{
    const size_t n = static_cast<size_t>(std::max(numJoints, 0));
    startPos_.assign(n, 0.0);
    targetPos_.assign(n, 0.0);
    startTimeSec_ = 0.0;
    effectiveDurationSec_ = std::max(defaultDurationSec, 0.1);
}

ResetPlanInfo JointResetTrajectory::start(double nowSec,
                                          const std::vector<double>& currentPos,
                                          const std::vector<double>& targetPos,
                                          double minDurationSec,
                                          double maxSpeedRadS)
{
    const size_t n = std::min(currentPos.size(), targetPos.size());
    startPos_.assign(currentPos.begin(), currentPos.begin() + static_cast<std::ptrdiff_t>(n));
    targetPos_.assign(targetPos.begin(), targetPos.begin() + static_cast<std::ptrdiff_t>(n));

    double maxDelta = 0.0;
    int maxDeltaIdx = 0;
    for (size_t i = 0; i < n; ++i)
    {
        const double delta = std::abs(targetPos_[i] - startPos_[i]);
        if (delta > maxDelta)
        {
            maxDelta = delta;
            maxDeltaIdx = static_cast<int>(i);
        }
    }

    const double minDurationBySpeed = (maxSpeedRadS > 1e-3) ? (1.5 * maxDelta / maxSpeedRadS) : 0.0;
    effectiveDurationSec_ = std::max({minDurationSec, minDurationBySpeed, 0.1});
    startTimeSec_ = nowSec;
    return {effectiveDurationSec_, maxDeltaIdx};
}

ResetEvalResult JointResetTrajectory::evaluate(double nowSec) const
{
    ResetEvalResult res;
    const size_t n = std::min(startPos_.size(), targetPos_.size());
    res.targetPos.assign(n, 0.0);

    const double u = std::clamp((nowSec - startTimeSec_) / std::max(effectiveDurationSec_, 0.1), 0.0, 1.0);
    const double blend = smoothstep(u);
    for (size_t i = 0; i < n; ++i)
    {
        const double q = startPos_[i] + blend * (targetPos_[i] - startPos_[i]);
        if (!std::isfinite(q))
        {
            res.nonFiniteError = true;
            return res;
        }
        res.targetPos[i] = q;
    }

    res.completed = (u >= 1.0);
    return res;
}

} // namespace pi_common
