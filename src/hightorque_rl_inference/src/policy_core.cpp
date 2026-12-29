#include "hightorque_rl_inference/policy_core.h"

#include <algorithm>
#include <cmath>
#include <yaml-cpp/yaml.h>

namespace hightorque_rl_inference
{

const char* policyStateToString(PolicyState state)
{
    switch (state)
    {
        case PolicyState::NOT_READY: return "NOT_READY";
        case PolicyState::RESETTING: return "RESETTING";
        case PolicyState::STANDBY:   return "STANDBY";
        case PolicyState::RUNNING:   return "RUNNING";
    }
    return "UNKNOWN";
}

std::vector<std::string> defaultMiniPiJointNames(int count)
{
    static const std::vector<std::string> kMiniPiJoints = {
        "l_hip_pitch", "l_hip_roll", "l_thigh", "l_calf", "l_ankle_pitch", "l_ankle_roll",
        "r_hip_pitch", "r_hip_roll", "r_thigh", "r_calf", "r_ankle_pitch", "r_ankle_roll"
    };
    std::vector<std::string> names;
    names.reserve(static_cast<size_t>(std::max(count, 0)));
    for (int i = 0; i < count; ++i)
    {
        if (i < static_cast<int>(kMiniPiJoints.size()))
        {
            names.push_back(kMiniPiJoints[static_cast<size_t>(i)]);
        }
        else
        {
            names.push_back("joint_" + std::to_string(i));
        }
    }
    return names;
}

PolicyConfig::PolicyConfig()
{
    clipActionsLower.assign(static_cast<size_t>(numActions), -100.0f);
    clipActionsUpper.assign(static_cast<size_t>(numActions), 100.0f);
    clipOutputLower = {-1.00f, -0.45f, -0.65f, -1.30f, -0.75f, -0.40f,
                       -1.00f, -0.45f, -0.65f, -1.30f, -0.75f, -0.40f};
    clipOutputUpper = {1.00f, 0.45f, 0.65f, 1.30f, 0.75f, 0.40f,
                       1.00f, 0.45f, 0.65f, 1.30f, 0.75f, 0.40f};

    defaultDofPos.assign(static_cast<size_t>(numActions), 0.0);
    policyToRbtMap = {0, 6, 1, 7, 2, 8, 3, 9, 4, 10, 5, 11};
    jointDirection.assign(static_cast<size_t>(numActions), 1);

    kp = {50.0, 40.0, 30.0, 50.0, 40.0, 20.0,
          50.0, 40.0, 30.0, 50.0, 40.0, 20.0};
    kd = {1.0, 1.0, 1.0, 1.0, 1.0, 1.0,
          1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
    motorDirection = {1, 1, -1, -1, 1, 1, -1, 1, -1, 1, -1, 1};
    mapIndex = {5, 4, 3, 2, 1, 0, 11, 10, 9, 8, 7, 6};
    urdfOffset = {-0.25, 0.00, 0.00, 0.65, -0.40, 0.00,
                  -0.25, 0.00, 0.00, 0.65, -0.40, 0.00};
    jointNames = defaultMiniPiJointNames(numActions);

    normalize();
}

PolicyConfig PolicyConfig::loadFromYaml(const std::string& path, std::string* errOut)
{
    PolicyConfig cfg;
    try
    {
        YAML::Node config = YAML::LoadFile(path);

        cfg.numActions = config["num_actions"].as<int>(cfg.numActions);
        cfg.useGaitPhase = config["use_gait_phase"].as<bool>(cfg.useGaitPhase);
        const int expectedSingleObs = 9 + 3 * cfg.numActions + (cfg.useGaitPhase ? 2 : 0);
        cfg.numSingleObs = config["num_single_obs"].as<int>(expectedSingleObs);
        cfg.frameStack = config["frame_stack"].as<int>(cfg.frameStack);
        cfg.historyOrder = config["history_order"].as<std::string>(cfg.historyOrder);
        cfg.historyBackfill = config["history_backfill"].as<bool>(cfg.historyBackfill);
        cfg.clipObs = config["clip_obs"].as<double>(cfg.clipObs);

        cfg.policyName = config["policy_name"].as<std::string>(cfg.policyName);

        cfg.dt = config["dt"].as<double>(cfg.dt);
        cfg.decimation = config["decimation"].as<int>(cfg.decimation);
        cfg.pdCtrlFreq = config["pd_ctrl_freq"].as<double>(cfg.pdCtrlFreq);

        if (config["cycle_time"])
        {
            cfg.cycleTime = config["cycle_time"].as<double>();
        }
        else if (config["frequency"])
        {
            cfg.cycleTime = config["frequency"].as<double>();
        }

        cfg.resetDuration = config["reset_duration"].as<double>(cfg.resetDuration);
        cfg.maxResetSpeed = config["max_reset_speed"].as<double>(cfg.maxResetSpeed);
        cfg.startupTimeout = config["startup_timeout"].as<double>(cfg.startupTimeout);
        cfg.stateTimeout = config["state_timeout"].as<double>(cfg.stateTimeout);
        cfg.dryRun = config["dry_run"].as<bool>(cfg.dryRun);
        cfg.allowRealOutput = config["allow_real_output"].as<bool>(cfg.allowRealOutput);
        cfg.autoDryRun = config["auto_dry_run"].as<bool>(cfg.autoDryRun);
        cfg.enableKeyboard = config["enable_keyboard"].as<bool>(cfg.enableKeyboard);
        cfg.monitorTopicPrefix = config["monitor_topic_prefix"].as<std::string>(cfg.monitorTopicPrefix);
        cfg.rbtStateTopic = config["rbt_state_topic"].as<std::string>(cfg.rbtStateTopic);

        cfg.protectKd = config["protect_kd"].as<double>(cfg.protectKd);
        cfg.tiltProtectEnable = config["tilt_protect_enable"].as<bool>(cfg.tiltProtectEnable);
        cfg.maxTiltRad = config["max_tilt_rad"].as<double>(cfg.maxTiltRad);
        cfg.faultProtectEnable = config["fault_protect_enable"].as<bool>(cfg.faultProtectEnable);
        cfg.joyVelEnable = config["joy_vel_enable"].as<bool>(cfg.joyVelEnable);
        cfg.publishRbtState = config["publish_rbt_state"].as<bool>(cfg.publishRbtState);

        if (config["kp"])
        {
            cfg.kp = config["kp"].as<std::vector<double>>();
        }
        if (config["kd"])
        {
            cfg.kd = config["kd"].as<std::vector<double>>();
        }
        if (config["joint_names"])
        {
            cfg.jointNames = config["joint_names"].as<std::vector<std::string>>();
        }

        cfg.cmdLinVelScale = config["cmd_lin_vel_scale"].as<double>(cfg.cmdLinVelScale);
        cfg.cmdAngVelScale = config["cmd_ang_vel_scale"].as<double>(cfg.cmdAngVelScale);
        cfg.rbtLinPosScale = config["rbt_lin_pos_scale"].as<double>(cfg.rbtLinPosScale);
        cfg.rbtLinVelScale = config["rbt_lin_vel_scale"].as<double>(cfg.rbtLinVelScale);
        cfg.rbtAngVelScale = config["rbt_ang_vel_scale"].as<double>(cfg.rbtAngVelScale);
        cfg.actionScale = config["action_scale"].as<double>(cfg.actionScale);
        cfg.standbyActionScale = config["standby_action_scale"].as<double>(cfg.standbyActionScale);

        cfg.cmdVelXMin = config["cmd_vel_x_min"].as<double>(cfg.cmdVelXMin);
        cfg.cmdVelXMax = config["cmd_vel_x_max"].as<double>(cfg.cmdVelXMax);
        cfg.cmdVelYMin = config["cmd_vel_y_min"].as<double>(cfg.cmdVelYMin);
        cfg.cmdVelYMax = config["cmd_vel_y_max"].as<double>(cfg.cmdVelYMax);
        cfg.cmdVelYawMin = config["cmd_vel_yaw_min"].as<double>(cfg.cmdVelYawMin);
        cfg.cmdVelYawMax = config["cmd_vel_yaw_max"].as<double>(cfg.cmdVelYawMax);

        if (config["clip_actions_lower"] && config["clip_actions_upper"])
        {
            const auto clipLower = config["clip_actions_lower"].as<std::vector<double>>();
            const auto clipUpper = config["clip_actions_upper"].as<std::vector<double>>();
            cfg.clipActionsLower.assign(static_cast<size_t>(cfg.numActions), -100.0f);
            cfg.clipActionsUpper.assign(static_cast<size_t>(cfg.numActions), 100.0f);
            for (int i = 0; i < cfg.numActions &&
                            i < static_cast<int>(clipLower.size()) &&
                            i < static_cast<int>(clipUpper.size());
                 ++i)
            {
                cfg.clipActionsLower[static_cast<size_t>(i)] = static_cast<float>(clipLower[static_cast<size_t>(i)]);
                cfg.clipActionsUpper[static_cast<size_t>(i)] = static_cast<float>(clipUpper[static_cast<size_t>(i)]);
            }
        }

        if (config["clip_output_lower"] && config["clip_output_upper"])
        {
            const auto outLower = config["clip_output_lower"].as<std::vector<double>>();
            const auto outUpper = config["clip_output_upper"].as<std::vector<double>>();
            cfg.clipOutputLower.assign(static_cast<size_t>(cfg.numActions), -1.5f);
            cfg.clipOutputUpper.assign(static_cast<size_t>(cfg.numActions), 1.5f);
            for (int i = 0; i < cfg.numActions &&
                            i < static_cast<int>(outLower.size()) &&
                            i < static_cast<int>(outUpper.size());
                 ++i)
            {
                cfg.clipOutputLower[static_cast<size_t>(i)] = static_cast<float>(outLower[static_cast<size_t>(i)]);
                cfg.clipOutputUpper[static_cast<size_t>(i)] = static_cast<float>(outUpper[static_cast<size_t>(i)]);
            }
        }

        if (config["default_dof_pos"])
        {
            cfg.defaultDofPos = config["default_dof_pos"].as<std::vector<double>>();
        }
        if (config["policy_to_rbt_map"])
        {
            cfg.policyToRbtMap = config["policy_to_rbt_map"].as<std::vector<int>>();
        }
        if (config["joint_direction"])
        {
            cfg.jointDirection = config["joint_direction"].as<std::vector<int>>();
        }
        if (config["motor_direction"])
        {
            cfg.motorDirection = config["motor_direction"].as<std::vector<int>>();
        }
        if (config["urdf_dof_pos_offset"])
        {
            cfg.urdfOffset = config["urdf_dof_pos_offset"].as<std::vector<double>>();
        }
        if (config["map_index"])
        {
            cfg.mapIndex = config["map_index"].as<std::vector<int>>();
        }
    }
    catch (const YAML::Exception& e)
    {
        if (errOut)
        {
            *errOut = e.what();
        }
    }

    cfg.normalize();
    return cfg;
}

void PolicyConfig::normalize()
{
    if (numActions <= 0)
    {
        numActions = 12;
    }
    if (frameStack <= 0)
    {
        frameStack = 1;
    }
    if (dt <= 1e-6)
    {
        dt = 0.005;
    }
    if (decimation <= 0)
    {
        decimation = 4;
    }
    rlCtrlFreq = 1.0 / (dt * static_cast<double>(decimation));
    if (pdCtrlFreq < 50.0)
    {
        pdCtrlFreq = 500.0;
    }
    if (cycleTime <= 1e-6)
    {
        cycleTime = 0.6;
    }
    if (resetDuration <= 1e-3)
    {
        resetDuration = 3.0;
    }
    if (startupTimeout <= 0.1)
    {
        startupTimeout = 10.0;
    }
    if (stateTimeout <= 0.05)
    {
        stateTimeout = 0.5;
    }
    if (historyOrder != "term" && historyOrder != "frame")
    {
        historyOrder = "term";
    }

    obsTermDims = {3, 3, 3, numActions, numActions, numActions};
    if (useGaitPhase)
    {
        obsTermDims.push_back(2);
    }
    int expectedSingleObs = 0;
    for (int dim : obsTermDims)
    {
        expectedSingleObs += dim;
    }
    numSingleObs = expectedSingleObs;

    const size_t n = static_cast<size_t>(numActions);
    std::vector<int> identityMap(n);
    for (int i = 0; i < numActions; ++i)
    {
        identityMap[static_cast<size_t>(i)] = i;
    }

    if (jointNames.size() != n)
    {
        jointNames = defaultMiniPiJointNames(numActions);
    }
    if (defaultDofPos.size() != n)
    {
        defaultDofPos.assign(n, 0.0);
    }
    if (policyToRbtMap.size() != n)
    {
        policyToRbtMap = identityMap;
    }
    if (jointDirection.size() != n)
    {
        jointDirection.assign(n, 1);
    }
    if (urdfOffset.size() != n)
    {
        urdfOffset.assign(n, 0.0);
    }
    if (motorDirection.size() != n)
    {
        motorDirection.assign(n, 1);
    }
    if (mapIndex.size() != n)
    {
        mapIndex = identityMap;
    }
    if (kp.size() != n)
    {
        kp.assign(n, 50.0);
    }
    if (kd.size() != n)
    {
        kd.assign(n, 1.0);
    }
    if (clipActionsLower.size() != n)
    {
        clipActionsLower.assign(n, -100.0f);
    }
    if (clipActionsUpper.size() != n)
    {
        clipActionsUpper.assign(n, 100.0f);
    }
    if (clipOutputLower.size() != n)
    {
        clipOutputLower.assign(n, -1.5f);
    }
    if (clipOutputUpper.size() != n)
    {
        clipOutputUpper.assign(n, 1.5f);
    }
}

double PolicyCore::smoothstep(double u)
{
    if (u <= 0.0)
    {
        return 0.0;
    }
    if (u >= 1.0)
    {
        return 1.0;
    }
    return u * u * (3.0 - 2.0 * u);
}

PolicyCore::PolicyCore(const PolicyConfig& cfg) : cfg_(cfg)
{
    cfg_.normalize();
    allocateBuffers();
}

void PolicyCore::reconfigure(const PolicyConfig& cfg)
{
    cfg_ = cfg;
    cfg_.normalize();
    allocateBuffers();
}

void PolicyCore::allocateBuffers()
{
    const int n = cfg_.numActions;
    robotJointPositions_ = Eigen::VectorXd::Zero(n);
    robotJointVelocities_ = Eigen::VectorXd::Zero(n);
    quat_ = Eigen::Quaterniond::Identity();
    eulerAngles_ = Eigen::Vector3d::Zero();
    projectedGravity_ = Eigen::Vector3d(0.0, 0.0, -1.0);
    baseAngVel_ = Eigen::Vector3d::Zero();
    command_ = Eigen::Vector3d::Zero();
    rawAction_ = Eigen::VectorXd::Zero(n);

    resetStartPos_.assign(static_cast<size_t>(n), 0.0);
    resetTargetPos_.assign(static_cast<size_t>(n), 0.0);
    effectiveResetDuration_ = cfg_.resetDuration;

    observations_ = Eigen::VectorXd::Zero(cfg_.numSingleObs);
    histObs_.clear();
    for (int i = 0; i < cfg_.frameStack; ++i)
    {
        histObs_.push_back(Eigen::VectorXd::Zero(cfg_.numSingleObs));
    }
    obsInput_.assign(static_cast<size_t>(cfg_.totalObsDim()), 0.0f);
    histInitialized_ = false;
    step_ = 0.0;
    state_ = PolicyState::NOT_READY;
}

void PolicyCore::resetHistory()
{
    step_ = 0.0;
    histInitialized_ = false;
    rawAction_.setZero();
    observations_.setZero();
    for (auto& frame : histObs_)
    {
        frame.setZero();
    }
    std::fill(obsInput_.begin(), obsInput_.end(), 0.0f);
}

void PolicyCore::resetToNotReady()
{
    state_ = PolicyState::NOT_READY;
    command_.setZero();
    resetHistory();
}

void PolicyCore::updateJointState(const double* qRbt, const double* dqRbt, int count)
{
    const int n = std::min(count, cfg_.numActions);
    for (int i = 0; i < n; ++i)
    {
        robotJointPositions_[i] = qRbt[i];
        robotJointVelocities_[i] = dqRbt[i];
    }
}

void PolicyCore::updateJointState(const std::vector<double>& qRbt, const std::vector<double>& dqRbt)
{
    const int n = static_cast<int>(std::min({qRbt.size(), dqRbt.size(), static_cast<size_t>(cfg_.numActions)}));
    for (int i = 0; i < n; ++i)
    {
        robotJointPositions_[i] = qRbt[static_cast<size_t>(i)];
        robotJointVelocities_[i] = dqRbt[static_cast<size_t>(i)];
    }
}

void PolicyCore::updateImu(double qw, double qx, double qy, double qz, double wx, double wy, double wz)
{
    if (!std::isfinite(qw) || !std::isfinite(qx) || !std::isfinite(qy) || !std::isfinite(qz) ||
        !std::isfinite(wx) || !std::isfinite(wy) || !std::isfinite(wz))
    {
        return;
    }
    quat_ = Eigen::Quaterniond(qw, qx, qy, qz);
    quatToEuler();
    computeProjectedGravity();
    baseAngVel_ << wx, wy, wz;
}

void PolicyCore::setCommand(double vx, double vy, double dyaw)
{
    if (!std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(dyaw))
    {
        return;
    }
    command_[0] = std::clamp(vx, cfg_.cmdVelXMin, cfg_.cmdVelXMax);
    command_[1] = std::clamp(vy, cfg_.cmdVelYMin, cfg_.cmdVelYMax);
    command_[2] = std::clamp(dyaw, cfg_.cmdVelYawMin, cfg_.cmdVelYawMax);
}

void PolicyCore::clearCommand()
{
    command_.setZero();
}

double PolicyCore::beginReset(double nowSec, int* maxDeltaIdxOut, double* maxDeltaOut)
{
    command_.setZero();
    resetHistory();

    const int n = cfg_.numActions;
    resetStartPos_.resize(static_cast<size_t>(n));
    for (int i = 0; i < n; ++i)
    {
        resetStartPos_[static_cast<size_t>(i)] = robotJointPositions_[i];
    }

    resetTargetPos_.assign(static_cast<size_t>(n), 0.0);
    for (int i = 0; i < n; ++i)
    {
        const int rbtIdx = cfg_.policyToRbtMap[static_cast<size_t>(i)];
        if (rbtIdx >= 0 && rbtIdx < n)
        {
            const double tgt = cfg_.defaultDofPos[static_cast<size_t>(i)] * cfg_.jointDirection[static_cast<size_t>(i)];
            resetTargetPos_[static_cast<size_t>(rbtIdx)] = std::clamp(
                tgt,
                static_cast<double>(cfg_.clipOutputLower[static_cast<size_t>(rbtIdx)]),
                static_cast<double>(cfg_.clipOutputUpper[static_cast<size_t>(rbtIdx)]));
        }
    }

    double maxDelta = 0.0;
    int maxDeltaIdx = 0;
    for (int i = 0; i < n; ++i)
    {
        const size_t idx = static_cast<size_t>(i);
        const double delta = std::abs(resetTargetPos_[idx] - resetStartPos_[idx]);
        if (delta > maxDelta)
        {
            maxDelta = delta;
            maxDeltaIdx = i;
        }
    }
    const double minDurationBySpeed = (cfg_.maxResetSpeed > 1e-3) ? (1.5 * maxDelta / cfg_.maxResetSpeed) : 0.0;
    effectiveResetDuration_ = std::max(cfg_.resetDuration, minDurationBySpeed);
    resetStartTimeSec_ = nowSec;
    state_ = PolicyState::RESETTING;

    if (maxDeltaIdxOut)
    {
        *maxDeltaIdxOut = maxDeltaIdx;
    }
    if (maxDeltaOut)
    {
        *maxDeltaOut = maxDelta;
    }
    return effectiveResetDuration_;
}

bool PolicyCore::toggleRunning()
{
    if (state_ == PolicyState::STANDBY)
    {
        resetHistory();
        step_ = 0.0;
        state_ = PolicyState::RUNNING;
        return true;
    }
    if (state_ == PolicyState::RUNNING)
    {
        state_ = PolicyState::STANDBY;
        return true;
    }
    return false;
}

double PolicyCore::currentTiltRad() const
{
    return std::acos(std::clamp(-projectedGravity_.z(), -1.0, 1.0));
}

bool PolicyCore::isTiltTripped(double* tiltRadOut) const
{
    const double tilt = currentTiltRad();
    if (tiltRadOut)
    {
        *tiltRadOut = tilt;
    }
    return cfg_.tiltProtectEnable && (tilt > cfg_.maxTiltRad);
}

void PolicyCore::quatToEuler()
{
    const double x = quat_.x();
    const double y = quat_.y();
    const double z = quat_.z();
    const double w = quat_.w();

    const double t0 = 2.0 * (w * x + y * z);
    const double t1 = 1.0 - 2.0 * (x * x + y * y);
    const double roll = std::atan2(t0, t1);

    const double t2 = std::clamp(2.0 * (w * y - z * x), -1.0, 1.0);
    const double pitch = std::asin(t2);

    const double t3 = 2.0 * (w * z + x * y);
    const double t4 = 1.0 - 2.0 * (y * y + z * z);
    const double yaw = std::atan2(t3, t4);

    eulerAngles_ << roll, pitch, yaw;
}

void PolicyCore::computeProjectedGravity()
{
    Eigen::Quaterniond q = quat_;
    if (q.squaredNorm() > 1e-12)
    {
        q.normalize();
        projectedGravity_ = q.conjugate() * Eigen::Vector3d(0.0, 0.0, -1.0);
    }
    else
    {
        projectedGravity_ = Eigen::Vector3d(0.0, 0.0, -1.0);
    }
}

void PolicyCore::updateObservation()
{
    if (observations_.size() != cfg_.numSingleObs)
    {
        observations_.resize(cfg_.numSingleObs);
    }
    observations_.setZero();

    const double cmdX = (state_ == PolicyState::STANDBY) ? 0.0 : command_[0];
    const double cmdY = (state_ == PolicyState::STANDBY) ? 0.0 : command_[1];
    const double cmdYaw = (state_ == PolicyState::STANDBY) ? 0.0 : command_[2];

    observations_.segment(0, 3) = baseAngVel_ * cfg_.rbtAngVelScale;
    observations_.segment(3, 3) = projectedGravity_;
    observations_[6] = cmdX * cfg_.cmdLinVelScale;
    observations_[7] = cmdY * cfg_.cmdLinVelScale;
    observations_[8] = cmdYaw * cfg_.cmdAngVelScale;

    for (int i = 0; i < cfg_.numActions; ++i)
    {
        const int rbtIdx = cfg_.policyToRbtMap[static_cast<size_t>(i)];
        const double q = robotJointPositions_[rbtIdx] * cfg_.jointDirection[static_cast<size_t>(i)] -
                         cfg_.defaultDofPos[static_cast<size_t>(i)];
        const double dq = robotJointVelocities_[rbtIdx] * cfg_.jointDirection[static_cast<size_t>(i)];
        observations_[9 + i] = q * cfg_.rbtLinPosScale;
        observations_[9 + cfg_.numActions + i] = dq * cfg_.rbtLinVelScale;
    }
    observations_.segment(9 + 2 * cfg_.numActions, cfg_.numActions) = rawAction_;

    if (cfg_.useGaitPhase)
    {
        const int phaseOffset = 9 + 3 * cfg_.numActions;
        if (state_ == PolicyState::STANDBY)
        {
            observations_[phaseOffset] = 0.0;
            observations_[phaseOffset + 1] = 1.0;
        }
        else
        {
            observations_[phaseOffset] = std::sin(2.0 * M_PI * step_);
            observations_[phaseOffset + 1] = std::cos(2.0 * M_PI * step_);
            step_ += (1.0 / cfg_.rlCtrlFreq) / cfg_.cycleTime;
            if (step_ >= 1.0)
            {
                step_ -= std::floor(step_);
            }
        }
    }

    if (cfg_.clipObs > 0.0)
    {
        for (int i = 0; i < cfg_.numSingleObs; ++i)
        {
            observations_[i] = std::clamp(observations_[i], -cfg_.clipObs, cfg_.clipObs);
        }
    }

    if (cfg_.historyBackfill && !histInitialized_)
    {
        for (auto& frame : histObs_)
        {
            frame = observations_;
        }
        histInitialized_ = true;
    }
    else
    {
        histObs_.push_back(observations_);
        histObs_.pop_front();
        histInitialized_ = true;
    }
}

void PolicyCore::flattenHistoryToInput()
{
    obsInput_.resize(static_cast<size_t>(cfg_.totalObsDim()));
    if (cfg_.historyOrder == "term")
    {
        int outOffset = 0;
        int termOffset = 0;
        for (int termDim : cfg_.obsTermDims)
        {
            for (int t = 0; t < cfg_.frameStack; ++t)
            {
                const Eigen::VectorXd& frame = histObs_[static_cast<size_t>(t)];
                for (int k = 0; k < termDim; ++k)
                {
                    obsInput_[static_cast<size_t>(outOffset + k)] = static_cast<float>(frame[termOffset + k]);
                }
                outOffset += termDim;
            }
            termOffset += termDim;
        }
    }
    else
    {
        for (int t = 0; t < cfg_.frameStack; ++t)
        {
            const Eigen::VectorXd& frame = histObs_[static_cast<size_t>(t)];
            for (int k = 0; k < cfg_.numSingleObs; ++k)
            {
                obsInput_[static_cast<size_t>(t * cfg_.numSingleObs + k)] = static_cast<float>(frame[k]);
            }
        }
    }
}

PolicyStepResult PolicyCore::step(double nowSec, const InferCallback& inferFn)
{
    PolicyStepResult result;
    result.state = state_;
    result.targetRbtPos.assign(static_cast<size_t>(cfg_.numActions), 0.0);

    if (state_ == PolicyState::NOT_READY)
    {
        return result;
    }

    if (state_ == PolicyState::RESETTING)
    {
        const double elapsed = nowSec - resetStartTimeSec_;
        const double u = std::clamp(elapsed / std::max(effectiveResetDuration_, 0.1), 0.0, 1.0);
        const double blend = smoothstep(u);

        for (int i = 0; i < cfg_.numActions; ++i)
        {
            const size_t idx = static_cast<size_t>(i);
            const double q = resetStartPos_[idx] + blend * (resetTargetPos_[idx] - resetStartPos_[idx]);
            if (!std::isfinite(q))
            {
                result.nonFiniteError = true;
                return result;
            }
            result.targetRbtPos[idx] = q;
        }

        result.hasTarget = true;
        if (u >= 1.0)
        {
            resetHistory();
            state_ = PolicyState::STANDBY;
            result.resetCompleted = true;
        }
        result.state = state_;
        return result;
    }

    // STANDBY 且 standbyActionScale <= 0 时保持复位目标位姿，同时累积零动作站立观测历史
    if (state_ == PolicyState::STANDBY && cfg_.standbyActionScale <= 0.0)
    {
        rawAction_.setZero();
        updateObservation();
        flattenHistoryToInput();
        result.targetRbtPos = resetTargetPos_;
        result.hasTarget = true;
        result.state = state_;
        return result;
    }

    // STANDBY (scale > 0) 或 RUNNING：构建观测、展平历史并执行推理
    updateObservation();
    flattenHistoryToInput();

    if (inferFn)
    {
        std::vector<float> rawOut(static_cast<size_t>(cfg_.numActions), 0.0f);
        if (inferFn(obsInput_.data(), static_cast<int>(obsInput_.size()), rawOut.data(), cfg_.numActions))
        {
            bool allOutFinite = true;
            for (int i = 0; i < cfg_.numActions; ++i)
            {
                if (!std::isfinite(rawOut[static_cast<size_t>(i)]))
                {
                    allOutFinite = false;
                    break;
                }
            }
            if (allOutFinite)
            {
                for (int i = 0; i < cfg_.numActions; ++i)
                {
                    const size_t idx = static_cast<size_t>(i);
                    rawAction_[i] = static_cast<double>(
                        std::clamp(rawOut[idx], cfg_.clipActionsLower[idx], cfg_.clipActionsUpper[idx]));
                }
            }
        }
    }

    const double scale = (state_ == PolicyState::RUNNING) ? cfg_.actionScale : cfg_.standbyActionScale;
    for (int i = 0; i < cfg_.numActions; ++i)
    {
        const int rbtIdx = cfg_.policyToRbtMap[static_cast<size_t>(i)];
        if (rbtIdx < 0 || rbtIdx >= cfg_.numActions)
        {
            continue;
        }
        const double targetQ = rawAction_[i] * scale + cfg_.defaultDofPos[static_cast<size_t>(i)];
        double rbtTarget = targetQ * cfg_.jointDirection[static_cast<size_t>(i)];
        rbtTarget = std::clamp(
            rbtTarget,
            static_cast<double>(cfg_.clipOutputLower[static_cast<size_t>(rbtIdx)]),
            static_cast<double>(cfg_.clipOutputUpper[static_cast<size_t>(rbtIdx)]));
        if (!std::isfinite(rbtTarget))
        {
            result.nonFiniteError = true;
            return result;
        }
        result.targetRbtPos[static_cast<size_t>(rbtIdx)] = rbtTarget;
    }

    result.hasTarget = true;
    result.state = state_;
    return result;
}

void PolicyCore::computePdTorques(const double* qRbt,
                                  const double* dqRbt,
                                  const double* targetRbt,
                                  int count,
                                  double kpScale,
                                  bool dampingOnly,
                                  double effortLimit,
                                  double* outTau) const
{
    const int n = std::min(count, cfg_.numActions);
    const double scale = std::clamp(kpScale, 0.0, 1.0);
    for (int i = 0; i < n; ++i)
    {
        const size_t idx = static_cast<size_t>(i);
        double tau = 0.0;
        if (dampingOnly)
        {
            tau = -cfg_.protectKd * dqRbt[i];
        }
        else
        {
            const double qDes = std::clamp(targetRbt[i], -3.14, 3.14);
            tau = (cfg_.kp[idx] * scale) * (qDes - qRbt[i]) - cfg_.kd[idx] * dqRbt[i];
        }
        if (effortLimit > 0.0)
        {
            tau = std::clamp(tau, -effortLimit, effortLimit);
        }
        outTau[i] = tau;
    }
}

double PolicyCore::motorToRobotPos(int rbtIdx, double qMtr) const
{
    const size_t idx = static_cast<size_t>(rbtIdx);
    return qMtr * cfg_.motorDirection[idx] - cfg_.urdfOffset[idx];
}

double PolicyCore::motorToRobotVel(int rbtIdx, double dqMtr) const
{
    return dqMtr * cfg_.motorDirection[static_cast<size_t>(rbtIdx)];
}

double PolicyCore::robotToMotorPos(int rbtIdx, double qRbt) const
{
    const size_t idx = static_cast<size_t>(rbtIdx);
    return (qRbt + cfg_.urdfOffset[idx]) * cfg_.motorDirection[idx];
}

} // namespace hightorque_rl_inference
