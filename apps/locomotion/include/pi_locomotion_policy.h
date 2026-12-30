// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#pragma once

#include <Eigen/Dense>
#include <cstdint>
#include <deque>
#include <functional>
#include <string>
#include <vector>

namespace pi_locomotion
{

enum class PolicyState : int { IDLE = 0, RESETTING = 1, STANDBY = 2, RUNNING = 3 };

const char* policyStateToString(PolicyState state);

struct PolicyConfig
{
    int numActions{0}, numSingleObs{0}, frameStack{0}, decimation{0};
    bool useGaitPhase{false}, historyBackfill{true};
    std::string historyOrder, policyPath, robotParamPath;
    std::vector<int> obsTermDims;

    double dt{0.0}, rlCtrlFreq{0.0}, pdCtrlFreq{0.0}, cycleTime{0.0};
    double cmdLinVelScale{1.0}, cmdAngVelScale{1.0}, rbtLinPosScale{1.0}, rbtLinVelScale{1.0};
    double rbtAngVelScale{1.0}, projGravScale{1.0}, lastActionScale{1.0};
    double cmdVelXMin{0.0}, cmdVelXMax{0.0}, cmdVelYMin{0.0}, cmdVelYMax{0.0}, cmdVelYawMin{0.0}, cmdVelYawMax{0.0};
    double clipObs{0.0}, actionScale{0.0};
    float rawActionClip{0.0f};

    std::vector<float> clipOutputLower, clipOutputUpper;
    std::vector<double> defaultDofPos, kp, kd;
    std::vector<int> policyToRbtMap, jointDirection, motorDirection, mapIndex;
    std::vector<std::string> jointNames;

    std::string joyDevice;
    double maxResetSpeed{0.0}, protectKd{0.0}, maxTiltRad{0.0};
    double resetDuration{0.0}, startupTimeout{0.0}, stateTimeout{0.0};
    bool tiltProtectEnable{true}, faultProtectEnable{false};

    bool dryRun{true};
    std::string monitorHost;
    uint16_t monitorPort{0}, imuUdpPort{0}, busCtrlPort{0};

    // Strict fail-fast loader: throws std::runtime_error if file or any required field is missing/invalid.
    static PolicyConfig loadFromFile(const std::string& path);
    void validate() const;
    int totalObsDim() const { return numSingleObs * frameStack; }
};

struct PolicyStepOutput
{
    bool ok{true};
    std::vector<double> targetRbtPos;
};

/**
 * @brief Pure RL locomotion policy (modeled on g1_deploy::g1_policy::Policy).
 */
class PolicyCore
{
public:
    using InferCallback = std::function<bool(const float* obs, int obsSize, float* rawActionOut, int actionSize)>;

    explicit PolicyCore(const PolicyConfig& cfg);

    const PolicyConfig& config() const { return cfg_; }
    std::vector<double> standingPose() const;

    void resetHistory();
    void updateJointState(const double* qRbt, const double* dqRbt, int count);
    void updateJointState(const std::vector<double>& qRbt, const std::vector<double>& dqRbt);
    void updateImu(double qw, double qx, double qy, double qz, double wx, double wy, double wz);
    void setCommand(double vx, double vy, double dyaw);
    void clearCommand() { command_.setZero(); }

    double currentTiltRad() const;
    bool isTiltTripped(double* tiltRadOut = nullptr) const;

    bool stepInPlace(const InferCallback& inferFn);
    const std::vector<double>& lastTarget() const { return targetOut_; }
    PolicyStepOutput step(const InferCallback& inferFn);

    const Eigen::Vector3d& projectedGravity() const { return projectedGravity_; }

private:
    void allocateBuffers();
    void updateObservation();

    PolicyConfig cfg_;
    Eigen::VectorXd robotJointPositions_, robotJointVelocities_, observations_, rawAction_;
    Eigen::Vector3d projectedGravity_{0.0, 0.0, -1.0}, baseAngVel_{Eigen::Vector3d::Zero()}, command_{Eigen::Vector3d::Zero()};
    std::deque<Eigen::VectorXd> histObs_;
    std::vector<float> obsInput_;
    std::vector<float> rawOut_;
    std::vector<double> targetOut_;
    bool histInitialized_{false};
    double step_{0.0};
};

} // namespace pi_locomotion
