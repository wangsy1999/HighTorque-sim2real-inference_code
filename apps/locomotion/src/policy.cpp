#include "pi_locomotion_policy.h"
#include "pi_common/config_utils.h"
#include "pi_common/control_safety.h"
#include "pi_common/observation_history.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace pi_locomotion
{

namespace
{

using pi_common::ConfigReader;

void loadCommandsAndActions(const ConfigReader& r, PolicyConfig& cfg, size_t n)
{
    const auto ranges = r.sub("commands").sub("base_velocity").sub("ranges");
    ranges.readRange("lin_vel_x", cfg.cmdVelXMin, cfg.cmdVelXMax);
    ranges.readRange("lin_vel_y", cfg.cmdVelYMin, cfg.cmdVelYMax);
    ranges.readRange("ang_vel_z", cfg.cmdVelYawMin, cfg.cmdVelYawMax);

    const auto act = r.sub("actions").sub("JointPositionAction");
    act.read("scale", cfg.actionScale);
    act.read("raw_clip", cfg.rawActionClip);
    act.readVec("clip_output_lower", cfg.clipOutputLower, n);
    act.readVec("clip_output_upper", cfg.clipOutputUpper, n);
}

void loadObservations(const ConfigReader& obs, PolicyConfig& cfg)
{
    obs.read("clip", cfg.clipObs);
    obs.read("history_length", cfg.frameStack);
    obs.sub("base_ang_vel").read("scale", cfg.rbtAngVelScale);
    obs.sub("projected_gravity").read("scale", cfg.projGravScale);
    obs.sub("joint_pos_rel").read("scale", cfg.rbtLinPosScale);
    obs.sub("joint_vel_rel").read("scale", cfg.rbtLinVelScale);
    obs.sub("last_action").read("scale", cfg.lastActionScale);
    const auto vc = obs.sub("velocity_commands");
    vc.read("lin_scale", cfg.cmdLinVelScale);
    vc.read("ang_scale", cfg.cmdAngVelScale);
    const auto gp = obs.sub("gait_phase");
    gp.read("enabled", cfg.useGaitPhase);
    gp.read("period", cfg.cycleTime);
}

void loadHardware(const ConfigReader& hw, PolicyConfig& cfg, size_t n)
{
    cfg.robotParamPath = hw.relPath("robot_param_path");
    hw.read("joy_device", cfg.joyDevice);
    hw.readVec("map_index", cfg.mapIndex, n);
    hw.readVec("motor_direction", cfg.motorDirection, n);
    hw.read("max_reset_speed", cfg.maxResetSpeed);
    hw.read("stop_kd", cfg.protectKd);
    hw.read("tilt_protect_enable", cfg.tiltProtectEnable);
    hw.read("max_tilt_rad", cfg.maxTiltRad);
    hw.read("fault_protect_enable", cfg.faultProtectEnable);
    hw.read("startup_timeout_s", cfg.startupTimeout);
    cfg.stateTimeout = hw.get<double>("state_timeout_ms") * 1e-3;
}

void loadRuntime(const ConfigReader& rt, PolicyConfig& cfg)
{
    rt.read("dry_run", cfg.dryRun);
    rt.read("allow_real_output", cfg.allowRealOutput);
    rt.read("auto_dry_run", cfg.autoDryRun);
    rt.read("enable_keyboard", cfg.enableKeyboard);
    rt.read("enable_joystick", cfg.enableJoystick);
    rt.read("joy_vel_enable", cfg.joyVelEnable);
    rt.read("publish_rbt_state", cfg.publishRbtState);
    rt.read("monitor_host", cfg.monitorHost);
    rt.readPort("monitor_port", cfg.monitorPort);
    rt.readPort("cmd_port", cfg.cmdPort);
    rt.readPort("imu_udp_port", cfg.imuUdpPort);
    rt.readPort("bus_ctrl_port", cfg.busCtrlPort);
}

} // namespace

const char* policyStateToString(PolicyState s)
{
    switch (s)
    {
        case PolicyState::NOT_READY: return "NOT_READY";
        case PolicyState::RESETTING: return "RESETTING";
        case PolicyState::STANDBY:   return "STANDBY";
        case PolicyState::RUNNING:   return "RUNNING";
    }
    return "UNKNOWN";
}

PolicyConfig PolicyConfig::loadFromFile(const std::string& path)
{
    const auto r = ConfigReader::fromFile(path);

    PolicyConfig cfg;
    r.read("num_actions", cfg.numActions);
    if (cfg.numActions <= 0) throw std::runtime_error("num_actions must be positive in " + path);
    const size_t n = static_cast<size_t>(cfg.numActions);

    r.read("reset_seconds", cfg.resetDuration);
    r.read("sim_dt", cfg.dt);
    r.read("decimation", cfg.decimation);
    r.read("pd_ctrl_freq", cfg.pdCtrlFreq);
    r.read("history_order", cfg.historyOrder);
    r.read("history_backfill", cfg.historyBackfill);
    cfg.policyPath = r.relPath("policy_path");

    r.readVec("joint_names", cfg.jointNames, n);
    r.readVec("joint_ids_map", cfg.policyToRbtMap, n);
    r.readVec("joint_direction", cfg.jointDirection, n);
    r.readVec("default_joint_pos", cfg.defaultDofPos, n);
    r.readVec("stiffness", cfg.kp, n);
    r.readVec("damping", cfg.kd, n);

    loadCommandsAndActions(r, cfg, n);
    loadObservations(r.sub("observations"), cfg);
    loadHardware(r.sub("hardware"), cfg, n);
    loadRuntime(r.sub("runtime"), cfg);

    cfg.rlCtrlFreq = 1.0 / (cfg.dt * static_cast<double>(cfg.decimation));
    cfg.obsTermDims = {3, 3, 3, cfg.numActions, cfg.numActions, cfg.numActions};
    if (cfg.useGaitPhase) cfg.obsTermDims.push_back(2);
    cfg.numSingleObs = 0;
    for (int d : cfg.obsTermDims) cfg.numSingleObs += d;

    cfg.validate();
    return cfg;
}

void PolicyConfig::validate() const
{
    if (numActions <= 0 || frameStack <= 0 || dt <= 1e-6 || decimation <= 0 || pdCtrlFreq < 50.0)
        throw std::runtime_error("Invalid timing or dimension parameters in policy config");
    if (rawActionClip <= 0.0f)
        throw std::runtime_error("raw_clip must be positive in policy config");
    if (resetDuration <= 1e-3 || startupTimeout <= 0.1 || stateTimeout <= 0.01)
        throw std::runtime_error("Invalid timeout/reset_seconds in policy config");
    if (useGaitPhase && cycleTime <= 1e-6)
        throw std::runtime_error("gait_phase.period must be positive");
    if (historyOrder != "term" && historyOrder != "frame" && historyOrder != "time")
        throw std::runtime_error("history_order must be 'term', 'frame', or 'time'");
    if (monitorHost.empty() || monitorPort == 0 || cmdPort == 0 || imuUdpPort == 0 || busCtrlPort == 0)
        throw std::runtime_error("Invalid runtime transport settings in policy config");

    const size_t n = static_cast<size_t>(numActions);
    std::string permErr;
    if (!pi_common::validateUniqueIndices(policyToRbtMap, n, &permErr))
        throw std::runtime_error("Invalid joint_ids_map: " + permErr);
    for (size_t i = 0; i < n; ++i)
    {
        if (kp[i] < 0.0 || kd[i] < 0.0)
            throw std::runtime_error("Negative stiffness/damping gain at joint " + std::to_string(i));
        if (clipOutputLower[i] > clipOutputUpper[i])
            throw std::runtime_error("Reversed clip_output bounds at joint " + std::to_string(i));
        if (jointDirection[i] != 1 && jointDirection[i] != -1)
            throw std::runtime_error("joint_direction must be +1 or -1");
        if (motorDirection[i] != 1 && motorDirection[i] != -1)
            throw std::runtime_error("motor_direction must be +1 or -1");
    }
}

PolicyCore::PolicyCore(const PolicyConfig& cfg) : cfg_(cfg)
{
    cfg_.validate();
    allocateBuffers();
}

std::vector<double> PolicyCore::standingPose() const
{
    std::vector<double> pose(static_cast<size_t>(cfg_.numActions), 0.0);
    for (int i = 0; i < cfg_.numActions; ++i)
    {
        const size_t idx = static_cast<size_t>(i);
        const size_t r = static_cast<size_t>(cfg_.policyToRbtMap[idx]);
        pose[r] = std::clamp(cfg_.defaultDofPos[idx] * cfg_.jointDirection[idx],
                             static_cast<double>(cfg_.clipOutputLower[r]),
                             static_cast<double>(cfg_.clipOutputUpper[r]));
    }
    return pose;
}

void PolicyCore::allocateBuffers()
{
    const int n = cfg_.numActions;
    robotJointPositions_ = Eigen::VectorXd::Zero(n);
    robotJointVelocities_ = Eigen::VectorXd::Zero(n);
    rawAction_ = Eigen::VectorXd::Zero(n);
    observations_ = Eigen::VectorXd::Zero(cfg_.numSingleObs);
    projectedGravity_ = Eigen::Vector3d(0.0, 0.0, -1.0);
    baseAngVel_.setZero();
    command_.setZero();
    histObs_.assign(static_cast<size_t>(cfg_.frameStack), Eigen::VectorXd::Zero(cfg_.numSingleObs));
    obsInput_.assign(static_cast<size_t>(cfg_.totalObsDim()), 0.0f);
    histInitialized_ = false;
    step_ = 0.0;
}

void PolicyCore::resetHistory()
{
    step_ = 0.0;
    histInitialized_ = false;
    rawAction_.setZero();
    observations_.setZero();
    for (auto& f : histObs_) f.setZero();
    std::fill(obsInput_.begin(), obsInput_.end(), 0.0f);
}

void PolicyCore::updateJointState(const double* q, const double* dq, int count)
{
    const int n = std::min(count, cfg_.numActions);
    for (int i = 0; i < n; ++i) { robotJointPositions_[i] = q[i]; robotJointVelocities_[i] = dq[i]; }
}

void PolicyCore::updateJointState(const std::vector<double>& q, const std::vector<double>& dq)
{
    updateJointState(q.data(), dq.data(), static_cast<int>(std::min({q.size(), dq.size(), static_cast<size_t>(cfg_.numActions)})));
}

void PolicyCore::updateImu(double qw, double qx, double qy, double qz, double wx, double wy, double wz)
{
    if (!std::isfinite(qw) || !std::isfinite(qx) || !std::isfinite(qy) || !std::isfinite(qz) ||
        !std::isfinite(wx) || !std::isfinite(wy) || !std::isfinite(wz)) return;
    pi_common::projectedGravityFromQuat(qw, qx, qy, qz,
                                        projectedGravity_[0], projectedGravity_[1], projectedGravity_[2]);
    baseAngVel_ << wx, wy, wz;
}

void PolicyCore::setCommand(double vx, double vy, double dyaw)
{
    if (!std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(dyaw)) return;
    command_[0] = std::clamp(vx, cfg_.cmdVelXMin, cfg_.cmdVelXMax);
    command_[1] = std::clamp(vy, cfg_.cmdVelYMin, cfg_.cmdVelYMax);
    command_[2] = std::clamp(dyaw, cfg_.cmdVelYawMin, cfg_.cmdVelYawMax);
}

double PolicyCore::currentTiltRad() const { return pi_common::tiltFromProjectedGravityZ(projectedGravity_.z()); }

bool PolicyCore::isTiltTripped(double* tiltOut) const
{
    const double t = currentTiltRad();
    if (tiltOut) *tiltOut = t;
    return cfg_.tiltProtectEnable && (t > cfg_.maxTiltRad);
}

void PolicyCore::updateObservation()
{
    observations_.segment(0, 3) = baseAngVel_ * cfg_.rbtAngVelScale;
    observations_.segment(3, 3) = projectedGravity_ * cfg_.projGravScale;
    observations_[6] = command_[0] * cfg_.cmdLinVelScale;
    observations_[7] = command_[1] * cfg_.cmdLinVelScale;
    observations_[8] = command_[2] * cfg_.cmdAngVelScale;

    for (int i = 0; i < cfg_.numActions; ++i)
    {
        const size_t idx = static_cast<size_t>(i);
        const int rbt = cfg_.policyToRbtMap[idx];
        observations_[9 + i] = (robotJointPositions_[rbt] * cfg_.jointDirection[idx] - cfg_.defaultDofPos[idx]) * cfg_.rbtLinPosScale;
        observations_[9 + cfg_.numActions + i] = robotJointVelocities_[rbt] * cfg_.jointDirection[idx] * cfg_.rbtLinVelScale;
    }
    observations_.segment(9 + 2 * cfg_.numActions, cfg_.numActions) = rawAction_ * cfg_.lastActionScale;

    if (cfg_.useGaitPhase)
    {
        const int off = 9 + 3 * cfg_.numActions;
        observations_[off]     = std::sin(2.0 * M_PI * step_);
        observations_[off + 1] = std::cos(2.0 * M_PI * step_);
        step_ += (1.0 / cfg_.rlCtrlFreq) / cfg_.cycleTime;
        if (step_ >= 1.0) step_ -= std::floor(step_);
    }
    if (cfg_.clipObs > 0.0) observations_ = observations_.cwiseMax(-cfg_.clipObs).cwiseMin(cfg_.clipObs);

    pi_common::pushHistory(histObs_, observations_, static_cast<size_t>(cfg_.frameStack), histInitialized_, cfg_.historyBackfill);
    pi_common::packObservationHistory(histObs_, cfg_.obsTermDims, cfg_.historyOrder == "term", obsInput_);
}

PolicyStepOutput PolicyCore::step(const InferCallback& inferFn)
{
    if (!inferFn) return {false, {}};
    updateObservation();

    std::vector<float> rawOut(static_cast<size_t>(cfg_.numActions), 0.0f);
    if (!inferFn(obsInput_.data(), static_cast<int>(obsInput_.size()), rawOut.data(), cfg_.numActions) ||
        !std::all_of(rawOut.begin(), rawOut.end(), [](float v) { return std::isfinite(v); }))
    {
        return {false, {}};
    }

    PolicyStepOutput out{true, std::vector<double>(static_cast<size_t>(cfg_.numActions), 0.0)};
    for (int i = 0; i < cfg_.numActions; ++i)
    {
        const size_t idx = static_cast<size_t>(i);
        const size_t r = static_cast<size_t>(cfg_.policyToRbtMap[idx]);
        rawAction_[i] = std::clamp(rawOut[idx], -cfg_.rawActionClip, cfg_.rawActionClip);
        out.targetRbtPos[r] = std::clamp(
            (rawAction_[i] * cfg_.actionScale + cfg_.defaultDofPos[idx]) * cfg_.jointDirection[idx],
            static_cast<double>(cfg_.clipOutputLower[r]),
            static_cast<double>(cfg_.clipOutputUpper[r]));
    }
    return out;
}

} // namespace pi_locomotion
