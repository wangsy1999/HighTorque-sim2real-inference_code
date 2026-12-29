#ifndef HIGHTORQUE_RL_INFERENCE_POLICY_CORE_H
#define HIGHTORQUE_RL_INFERENCE_POLICY_CORE_H

#include <Eigen/Dense>
#include <deque>
#include <functional>
#include <string>
#include <vector>

namespace hightorque_rl_inference
{

enum class PolicyState : int
{
    NOT_READY = 0,
    RESETTING = 1,
    STANDBY = 2,
    RUNNING = 3
};

const char* policyStateToString(PolicyState state);

std::vector<std::string> defaultMiniPiJointNames(int count);

struct PolicyConfig
{
    int numActions{12};
    bool useGaitPhase{true};
    int numSingleObs{47};
    int frameStack{5};
    std::string historyOrder{"term"};
    bool historyBackfill{true};
    std::vector<int> obsTermDims;

    std::string policyName{"mini_pi_locomotion_20261226_rk3588.rknn"};

    double dt{0.005};
    int decimation{4};
    double rlCtrlFreq{50.0};
    double pdCtrlFreq{500.0};
    double cycleTime{0.6};

    double cmdLinVelScale{1.0};
    double cmdAngVelScale{1.0};
    double rbtLinPosScale{1.0};
    double rbtLinVelScale{0.05};
    double rbtAngVelScale{0.2};

    double cmdVelXMin{-0.30};
    double cmdVelXMax{0.60};
    double cmdVelYMin{-0.30};
    double cmdVelYMax{0.30};
    double cmdVelYawMin{-0.50};
    double cmdVelYawMax{0.50};

    double clipObs{0.0};
    std::vector<float> clipActionsLower;
    std::vector<float> clipActionsUpper;
    std::vector<float> clipOutputLower;
    std::vector<float> clipOutputUpper;

    double actionScale{0.25};
    double standbyActionScale{0.0};

    std::vector<double> defaultDofPos;
    std::vector<int> policyToRbtMap;
    std::vector<int> jointDirection;

    std::vector<double> kp;
    std::vector<double> kd;
    std::vector<int> motorDirection;
    std::vector<int> mapIndex;
    std::vector<double> urdfOffset;

    double maxResetSpeed{0.50};
    double protectKd{1.0};
    bool tiltProtectEnable{true};
    double maxTiltRad{0.80};
    bool faultProtectEnable{false};
    bool joyVelEnable{true};
    bool publishRbtState{true};
    std::string rbtStateTopic{"/hightorque_rl/monitor/state"};

    bool dryRun{true};
    bool allowRealOutput{true};
    bool autoDryRun{false};
    bool enableKeyboard{true};
    double resetDuration{3.0};
    double startupTimeout{10.0};
    double stateTimeout{0.5};
    std::string monitorTopicPrefix{"/hightorque_rl/monitor"};
    std::vector<std::string> jointNames;

    PolicyConfig();

    static PolicyConfig loadFromYaml(const std::string& path, std::string* errOut = nullptr);
    void normalize();
    int totalObsDim() const { return numSingleObs * frameStack; }
};

struct PolicyStepResult
{
    PolicyState state{PolicyState::NOT_READY};
    bool hasTarget{false};
    bool resetCompleted{false};
    bool nonFiniteError{false};
    std::vector<double> targetRbtPos;
};

/**
 * @brief ROS-independent core RL policy controller shared by both the real-robot
 *        ROS1 node and the standalone MuJoCo sim2sim runner.
 *        零 ROS 依赖的核心 RL 策略控制器：实机 ROS 节点与无 ROS MuJoCo Sim2Sim 共用同一份代码。
 */
class PolicyCore
{
public:
    using InferCallback = std::function<bool(const float* obs, int obsSize, float* rawActionOut, int actionSize)>;

    explicit PolicyCore(const PolicyConfig& cfg);

    static double smoothstep(double u);

    void reconfigure(const PolicyConfig& cfg);

    const PolicyConfig& config() const { return cfg_; }
    PolicyConfig& mutableConfig() { return cfg_; }

    PolicyState state() const { return state_; }
    void setState(PolicyState state) { state_ = state; }

    void resetHistory();
    void resetToNotReady();

    // 更新机器人坐标系下的关节状态 (L_0..5, R_0..5)
    void updateJointState(const double* qRbt, const double* dqRbt, int count);
    void updateJointState(const std::vector<double>& qRbt, const std::vector<double>& dqRbt);

    // 更新 IMU（四元数采用标量在前 [w, x, y, z]，角速度在机体坐标系 [wx, wy, wz]）
    void updateImu(double qw, double qx, double qy, double qz, double wx, double wy, double wz);

    void setCommand(double vx, double vy, double dyaw);
    void clearCommand();

    // 从当前实测关节角启动 smoothstep 平滑复位，返回实际复位时长 [s]
    double beginReset(double nowSec, int* maxDeltaIdxOut = nullptr, double* maxDeltaOut = nullptr);

    // STANDBY <-> RUNNING 切换；若当前状态不可切换返回 false
    bool toggleRunning();

    // 倾角计算与保护判定
    double currentTiltRad() const;
    bool isTiltTripped(double* tiltRadOut = nullptr) const;

    // 单步策略推进（50 Hz 周期调用）：包含复位插值、观测构建、历史拼接、推理回调、动作缩放与安全限幅
    PolicyStepResult step(double nowSec, const InferCallback& inferFn);

    // 500 Hz 底层 PD 力矩计算（供 Sim2Sim 复用，与实机 PD 增益与阻尼保护一致）
    void computePdTorques(const double* qRbt,
                          const double* dqRbt,
                          const double* targetRbt,
                          int count,
                          double kpScale,
                          bool dampingOnly,
                          double effortLimit,
                          double* outTau) const;

    // 电机空间 <-> 机器人空间坐标变换（与 libsim2real mtr2rbt_map / rbt2mtr_map 完全一致）
    double motorToRobotPos(int rbtIdx, double qMtr) const;
    double motorToRobotVel(int rbtIdx, double dqMtr) const;
    double robotToMotorPos(int rbtIdx, double qRbt) const;

    const Eigen::VectorXd& robotJointPositions() const { return robotJointPositions_; }
    const Eigen::VectorXd& robotJointVelocities() const { return robotJointVelocities_; }
    const Eigen::Quaterniond& quaternion() const { return quat_; }
    const Eigen::Vector3d& eulerAngles() const { return eulerAngles_; }
    const Eigen::Vector3d& projectedGravity() const { return projectedGravity_; }
    const Eigen::Vector3d& baseAngVel() const { return baseAngVel_; }
    const Eigen::Vector3d& command() const { return command_; }
    const Eigen::VectorXd& rawAction() const { return rawAction_; }
    const std::vector<float>& lastObsInput() const { return obsInput_; }
    const std::vector<double>& resetStartPos() const { return resetStartPos_; }
    const std::vector<double>& resetTargetPos() const { return resetTargetPos_; }
    double effectiveResetDuration() const { return effectiveResetDuration_; }
    double gaitPhase() const { return step_; }

private:
    void allocateBuffers();
    void updateObservation();
    void flattenHistoryToInput();
    void quatToEuler();
    void computeProjectedGravity();

    PolicyConfig cfg_;
    PolicyState state_{PolicyState::NOT_READY};

    Eigen::VectorXd robotJointPositions_;
    Eigen::VectorXd robotJointVelocities_;
    Eigen::Quaterniond quat_{Eigen::Quaterniond::Identity()};
    Eigen::Vector3d eulerAngles_{Eigen::Vector3d::Zero()};
    Eigen::Vector3d projectedGravity_{0.0, 0.0, -1.0};
    Eigen::Vector3d baseAngVel_{Eigen::Vector3d::Zero()};
    Eigen::Vector3d command_{Eigen::Vector3d::Zero()};

    Eigen::VectorXd observations_;
    std::deque<Eigen::VectorXd> histObs_;
    std::vector<float> obsInput_;
    Eigen::VectorXd rawAction_;
    bool histInitialized_{false};
    double step_{0.0};

    double resetStartTimeSec_{0.0};
    double effectiveResetDuration_{3.0};
    std::vector<double> resetStartPos_;
    std::vector<double> resetTargetPos_;
};

} // namespace hightorque_rl_inference

#endif // HIGHTORQUE_RL_INFERENCE_POLICY_CORE_H
