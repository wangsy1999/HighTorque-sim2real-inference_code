#pragma once

#include <vector>

namespace pi_common
{

struct ResetPlanInfo
{
    double durationSec{0.0};
    int maxDeltaIdx{0};
    double maxDeltaRad{0.0};
};

struct ResetEvalResult
{
    bool completed{false};
    bool nonFiniteError{false};
    std::vector<double> targetPos;
};

class JointResetTrajectory
{
public:
    static double smoothstep(double u);

    void configure(int numJoints, double defaultDurationSec);

    ResetPlanInfo start(double nowSec,
                        const std::vector<double>& currentPos,
                        const std::vector<double>& targetPos,
                        double minDurationSec,
                        double maxSpeedRadS);

    ResetEvalResult evaluate(double nowSec) const;

    const std::vector<double>& startPos() const { return startPos_; }
    const std::vector<double>& targetPos() const { return targetPos_; }
    double effectiveDuration() const { return effectiveDurationSec_; }

private:
    double startTimeSec_{0.0};
    double effectiveDurationSec_{3.0};
    std::vector<double> startPos_;
    std::vector<double> targetPos_;
};

} // namespace pi_common
