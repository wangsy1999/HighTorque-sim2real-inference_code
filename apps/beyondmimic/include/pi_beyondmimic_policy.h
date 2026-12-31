// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#pragma once

#include <Eigen/Dense>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace pi_beyondmimic
{

enum class PolicyState : int { IDLE = 0, RESETTING = 1, STANDBY = 2, RUNNING = 3 };

const char* policyStateToString(PolicyState state);

struct MotionClip
{
    uint32_t numFrames{0};
    uint32_t numJoints{0};
    float fps{50.0f};
    std::vector<float> jointPos;        // [numFrames * numJoints]
    std::vector<float> jointVel;        // [numFrames * numJoints]
    std::vector<float> anchorQuatWxyz;  // [numFrames * 4]
    std::vector<float> anchorPosW;      // [numFrames * 3]

    static MotionClip loadFromFile(const std::string& path);
    bool empty() const { return numFrames == 0; }
};

struct BeyondMimicConfig
{
    int numActions{0}, decimation{0};
    bool loopMotion{true}, initToMotionStart{true};
    std::string policyPath, motionPath, robotParamPath;

    double dt{0.0}, rlCtrlFreq{0.0}, pdCtrlFreq{0.0};
    double rbtAngVelScale{1.0}, rbtLinPosScale{1.0}, rbtLinVelScale{1.0}, lastActionScale{1.0};
    double clipObs{0.0};
    float rawActionClip{0.0f};

    std::vector<double> actionScale, effortLimit;
    std::vector<float> clipOutputLower, clipOutputUpper;
    std::vector<double> defaultDofPos, kp, kd;
    std::vector<int> policyToRbtMap, jointDirection, motorDirection, mapIndex;
    std::vector<double> urdfOffset;
    struct AuxHoldConfig
    {
        int motorIndex{-1};
        int direction{1};
        double targetPos{0.0};
        double kp{0.0};
        double kd{0.0};
    };
    std::vector<AuxHoldConfig> auxHoldJoints;
    std::vector<std::string> jointNames;

    std::string joyDevice;
    double maxResetSpeed{0.0}, protectKd{0.0}, maxTiltRad{0.0};
    double resetDuration{0.0}, startupTimeout{0.0}, stateTimeout{0.0};
    bool tiltProtectEnable{true}, faultProtectEnable{false};

    bool dryRun{true};
    std::string monitorHost;
    uint16_t monitorPort{0}, imuUdpPort{0}, busCtrlPort{0};

    static BeyondMimicConfig loadFromFile(const std::string& path);
    void validate() const;
    // [motion_q(N), motion_dq(N), anchor_ori_b(6), ang_vel(3), q_rel(N), dq(N), last_action(N)]
    int totalObsDim() const { return 9 + 5 * numActions; }
};

struct PolicyStepOutput
{
    bool ok{true};
    bool motionFinished{false};
    uint32_t frameIndex{0};
    std::vector<double> targetRbtPos;
};

/**
 * @brief Pure BeyondMimic motion-tracking policy core (no hardware or ROS dependency).
 */
class BeyondMimicCore
{
public:
    using InferCallback = std::function<bool(const float* obs, int obsSize, float* rawActionOut, int actionSize)>;

    BeyondMimicCore(const BeyondMimicConfig& cfg, MotionClip motion);

    const BeyondMimicConfig& config() const { return cfg_; }
    const MotionClip& motion() const { return motion_; }
    std::vector<double> standingPose() const;
    std::vector<double> motionStartPose() const;

    void resetMotion();
    void updateJointState(const double* qRbt, const double* dqRbt, int count);
    void updateJointState(const std::vector<double>& qRbt, const std::vector<double>& dqRbt);
    void updateImu(double qw, double qx, double qy, double qz, double wx, double wy, double wz);

    double currentTiltRad() const;
    bool isTiltTripped(double* tiltRadOut = nullptr) const;
    uint32_t currentFrame() const { return frameIndex_; }

    bool stepInPlace(const InferCallback& inferFn, bool* motionFinishedOut = nullptr);
    const std::vector<double>& lastTarget() const { return targetOut_; }
    PolicyStepOutput step(const InferCallback& inferFn);

    const Eigen::Vector3d& projectedGravity() const { return projectedGravity_; }

private:
    void buildObservation(uint32_t frameIdx);

    BeyondMimicConfig cfg_;
    MotionClip motion_;
    Eigen::VectorXd robotJointPositions_, robotJointVelocities_, rawAction_;
    Eigen::Quaterniond baseQuat_{Eigen::Quaterniond::Identity()};
    Eigen::Vector3d projectedGravity_{0.0, 0.0, -1.0}, baseAngVel_{Eigen::Vector3d::Zero()};
    std::vector<float> obsInput_;
    std::vector<float> rawOut_;
    std::vector<double> targetOut_;
    uint32_t frameIndex_{0};
};

} // namespace pi_beyondmimic
