#pragma once

#include <Eigen/Dense>
#include <cstdint>
#include <deque>
#include <functional>
#include <string>
#include <vector>

namespace pi_locomotion
{

enum class PolicyState : int { NOT_READY = 0, RESETTING = 1, STANDBY = 2, RUNNING = 3 };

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
    double clipObs{0.0}, actionScale{0.0}, standbyActionScale{0.0};
    float rawActionClip{0.0f};

    std::vector<float> clipOutputLower, clipOutputUpper;
    std::vector<double> defaultDofPos, kp, kd;
    std::vector<int> policyToRbtMap, jointDirection, motorDirection, mapIndex;
    std::vector<std::string> jointNames;

    std::string imuSource, imuPort, joyDevice, canIface, oledPort;
    uint32_t imuBaudrate{0};
    double maxResetSpeed{0.0}, protectKd{0.0}, maxTiltRad{0.0};
    double resetDuration{0.0}, startupTimeout{0.0}, stateTimeout{0.0};
    bool tiltProtectEnable{true}, faultProtectEnable{false};

    bool dryRun{true}, allowRealOutput{true}, autoDryRun{false};
    bool enableKeyboard{true}, enableJoystick{true}, joyVelEnable{true}, publishRbtState{true};
    std::string monitorHost;
    uint16_t monitorPort{0}, cmdPort{0}, imuUdpPort{0}, busCtrlPort{0};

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

    PolicyStepOutput step(const InferCallback& inferFn, bool standby = false);

    void computePdTorques(const double* qRbt, const double* dqRbt, const double* targetRbt,
                          int count, double kpScale, bool dampingOnly, double effortLimit, double* outTau) const;

    const Eigen::Vector3d& projectedGravity() const { return projectedGravity_; }
    const std::vector<float>& lastObsInput() const { return obsInput_; }

private:
    void allocateBuffers();
    void updateObservation(bool standby);

    PolicyConfig cfg_;
    Eigen::VectorXd robotJointPositions_, robotJointVelocities_, observations_, rawAction_;
    Eigen::Quaterniond quat_{Eigen::Quaterniond::Identity()};
    Eigen::Vector3d projectedGravity_{0.0, 0.0, -1.0}, baseAngVel_{Eigen::Vector3d::Zero()}, command_{Eigen::Vector3d::Zero()};
    std::deque<Eigen::VectorXd> histObs_;
    std::vector<float> obsInput_;
    bool histInitialized_{false};
    double step_{0.0};
};

} // namespace pi_locomotion
