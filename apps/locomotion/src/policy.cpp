#include "pi_locomotion_policy.h"
#include "pi_common/config_utils.h"
#include "pi_common/control_safety.h"
#include "pi_common/observation_history.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <yaml-cpp/yaml.h>

namespace pi_locomotion
{

namespace
{

void requireRangePair(const YAML::Node& parent, const char* key, double& lo, double& hi, const std::string& ctx)
{
    const auto r = pi_common::requireVec<double>(parent, key, 2, ctx);
    if (r[0] > r[1]) throw std::runtime_error("Reversed range '" + std::string(key) + "' in " + ctx);
    lo = r[0];
    hi = r[1];
}

uint16_t requirePort(const YAML::Node& parent, const char* key, const std::string& ctx)
{
    const int p = pi_common::requireScalar<int>(parent, key, ctx);
    if (p < 1 || p > 65535) throw std::runtime_error("Invalid UDP port '" + std::string(key) + "' in " + ctx);
    return static_cast<uint16_t>(p);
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
    if (path.empty()) throw std::runtime_error("Policy config path is empty (pass --config <json>)");
    const YAML::Node root = YAML::LoadFile(path);

    PolicyConfig cfg;
    cfg.numActions = pi_common::requireScalar<int>(root, "num_actions", path);
    if (cfg.numActions <= 0) throw std::runtime_error("num_actions must be positive in " + path);
    const size_t n = static_cast<size_t>(cfg.numActions);

    cfg.resetDuration   = pi_common::requireScalar<double>(root, "reset_seconds", path);
    cfg.dt              = pi_common::requireScalar<double>(root, "sim_dt", path);
    cfg.decimation      = pi_common::requireScalar<int>(root, "decimation", path);
    cfg.pdCtrlFreq      = pi_common::requireScalar<double>(root, "pd_ctrl_freq", path);
    cfg.historyOrder    = pi_common::requireScalar<std::string>(root, "history_order", path);
    cfg.historyBackfill = pi_common::requireScalar<bool>(root, "history_backfill", path);
    cfg.policyPath      = pi_common::resolveRelativePath(path, pi_common::requireScalar<std::string>(root, "policy_path", path));

    cfg.jointNames     = pi_common::requireVec<std::string>(root, "joint_names", n, path);
    cfg.policyToRbtMap = pi_common::requireVec<int>(root, "joint_ids_map", n, path);
    cfg.jointDirection = pi_common::requireVec<int>(root, "joint_direction", n, path);
    cfg.defaultDofPos  = pi_common::requireVec<double>(root, "default_joint_pos", n, path);
    cfg.kp             = pi_common::requireVec<double>(root, "stiffness", n, path);
    cfg.kd             = pi_common::requireVec<double>(root, "damping", n, path);

    const YAML::Node ranges = pi_common::requireNode(
        pi_common::requireNode(pi_common::requireNode(root, "commands", path), "base_velocity", path), "ranges", path);
    requireRangePair(ranges, "lin_vel_x", cfg.cmdVelXMin, cfg.cmdVelXMax, path);
    requireRangePair(ranges, "lin_vel_y", cfg.cmdVelYMin, cfg.cmdVelYMax, path);
    requireRangePair(ranges, "ang_vel_z", cfg.cmdVelYawMin, cfg.cmdVelYawMax, path);

    const YAML::Node act = pi_common::requireNode(pi_common::requireNode(root, "actions", path), "JointPositionAction", path);
    cfg.actionScale        = pi_common::requireScalar<double>(act, "scale", path);
    cfg.standbyActionScale = pi_common::requireScalar<double>(act, "standby_scale", path);
    cfg.rawActionClip      = pi_common::requireScalar<float>(act, "raw_clip", path);
    cfg.clipOutputLower    = pi_common::requireVec<float>(act, "clip_output_lower", n, path);
    cfg.clipOutputUpper    = pi_common::requireVec<float>(act, "clip_output_upper", n, path);

    const YAML::Node obs = pi_common::requireNode(root, "observations", path);
    cfg.clipObs         = pi_common::requireScalar<double>(obs, "clip", path);
    cfg.frameStack      = pi_common::requireScalar<int>(obs, "history_length", path);
    cfg.rbtAngVelScale  = pi_common::requireScalar<double>(pi_common::requireNode(obs, "base_ang_vel", path), "scale", path);
    cfg.projGravScale   = pi_common::requireScalar<double>(pi_common::requireNode(obs, "projected_gravity", path), "scale", path);
    cfg.rbtLinPosScale  = pi_common::requireScalar<double>(pi_common::requireNode(obs, "joint_pos_rel", path), "scale", path);
    cfg.rbtLinVelScale  = pi_common::requireScalar<double>(pi_common::requireNode(obs, "joint_vel_rel", path), "scale", path);
    cfg.lastActionScale = pi_common::requireScalar<double>(pi_common::requireNode(obs, "last_action", path), "scale", path);
    const YAML::Node vc = pi_common::requireNode(obs, "velocity_commands", path);
    cfg.cmdLinVelScale  = pi_common::requireScalar<double>(vc, "lin_scale", path);
    cfg.cmdAngVelScale  = pi_common::requireScalar<double>(vc, "ang_scale", path);
    const YAML::Node gp = pi_common::requireNode(obs, "gait_phase", path);
    cfg.useGaitPhase    = pi_common::requireScalar<bool>(gp, "enabled", path);
    cfg.cycleTime       = pi_common::requireScalar<double>(gp, "period", path);

    const YAML::Node hw = pi_common::requireNode(root, "hardware", path);
    cfg.robotParamPath     = pi_common::resolveRelativePath(path, pi_common::requireScalar<std::string>(hw, "robot_param_path", path));
    cfg.imuSource          = pi_common::requireScalar<std::string>(hw, "imu_source", path);
    cfg.imuPort            = pi_common::requireScalar<std::string>(hw, "imu_port", path);
    cfg.imuBaudrate        = pi_common::requireScalar<uint32_t>(hw, "imu_baud", path);
    cfg.joyDevice          = pi_common::requireScalar<std::string>(hw, "joy_device", path);
    cfg.canIface           = pi_common::requireScalar<std::string>(hw, "can_iface", path);
    cfg.oledPort           = pi_common::requireScalar<std::string>(hw, "oled_port", path);
    cfg.mapIndex           = pi_common::requireVec<int>(hw, "map_index", n, path);
    cfg.motorDirection     = pi_common::requireVec<int>(hw, "motor_direction", n, path);
    cfg.maxResetSpeed      = pi_common::requireScalar<double>(hw, "max_reset_speed", path);
    cfg.protectKd          = pi_common::requireScalar<double>(hw, "stop_kd", path);
    cfg.tiltProtectEnable  = pi_common::requireScalar<bool>(hw, "tilt_protect_enable", path);
    cfg.maxTiltRad         = pi_common::requireScalar<double>(hw, "max_tilt_rad", path);
    cfg.faultProtectEnable = pi_common::requireScalar<bool>(hw, "fault_protect_enable", path);
    cfg.startupTimeout     = pi_common::requireScalar<double>(hw, "startup_timeout_s", path);
    cfg.stateTimeout       = pi_common::requireScalar<double>(hw, "state_timeout_ms", path) * 1e-3;

    const YAML::Node rt = pi_common::requireNode(root, "runtime", path);
    cfg.dryRun          = pi_common::requireScalar<bool>(rt, "dry_run", path);
    cfg.allowRealOutput = pi_common::requireScalar<bool>(rt, "allow_real_output", path);
    cfg.autoDryRun      = pi_common::requireScalar<bool>(rt, "auto_dry_run", path);
    cfg.enableKeyboard  = pi_common::requireScalar<bool>(rt, "enable_keyboard", path);
    cfg.enableJoystick  = pi_common::requireScalar<bool>(rt, "enable_joystick", path);
    cfg.joyVelEnable    = pi_common::requireScalar<bool>(rt, "joy_vel_enable", path);
    cfg.publishRbtState = pi_common::requireScalar<bool>(rt, "publish_rbt_state", path);
    cfg.monitorHost     = pi_common::requireScalar<std::string>(rt, "monitor_host", path);
    cfg.monitorPort     = requirePort(rt, "monitor_port", path);
    cfg.cmdPort         = requirePort(rt, "cmd_port", path);
    cfg.imuUdpPort      = requirePort(rt, "imu_udp_port", path);
    cfg.busCtrlPort     = requirePort(rt, "bus_ctrl_port", path);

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
    if (imuSource != "auto" && imuSource != "udp" && imuSource != "serial")
        throw std::runtime_error("imu_source must be 'auto', 'udp', or 'serial'");
    if (imuBaudrate == 0 || monitorHost.empty() || monitorPort == 0 || cmdPort == 0 || imuUdpPort == 0 || busCtrlPort == 0)
        throw std::runtime_error("Invalid hardware/runtime transport settings in policy config");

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
    quat_ = Eigen::Quaterniond::Identity();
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
    quat_ = Eigen::Quaterniond(qw, qx, qy, qz);
    projectedGravity_ = (quat_.squaredNorm() > 1e-12)
                            ? (quat_.normalized().conjugate() * Eigen::Vector3d(0.0, 0.0, -1.0))
                            : Eigen::Vector3d(0.0, 0.0, -1.0);
    baseAngVel_ << wx, wy, wz;
}

void PolicyCore::setCommand(double vx, double vy, double dyaw)
{
    if (!std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(dyaw)) return;
    command_[0] = std::clamp(vx, cfg_.cmdVelXMin, cfg_.cmdVelXMax);
    command_[1] = std::clamp(vy, cfg_.cmdVelYMin, cfg_.cmdVelYMax);
    command_[2] = std::clamp(dyaw, cfg_.cmdVelYawMin, cfg_.cmdVelYawMax);
}

double PolicyCore::currentTiltRad() const { return std::acos(std::clamp(-projectedGravity_.z(), -1.0, 1.0)); }

bool PolicyCore::isTiltTripped(double* tiltOut) const
{
    const double t = currentTiltRad();
    if (tiltOut) *tiltOut = t;
    return cfg_.tiltProtectEnable && (t > cfg_.maxTiltRad);
}

void PolicyCore::updateObservation(bool standby)
{
    observations_.setZero();
    observations_.segment(0, 3) = baseAngVel_ * cfg_.rbtAngVelScale;
    observations_.segment(3, 3) = projectedGravity_ * cfg_.projGravScale;
    observations_[6] = standby ? 0.0 : command_[0] * cfg_.cmdLinVelScale;
    observations_[7] = standby ? 0.0 : command_[1] * cfg_.cmdLinVelScale;
    observations_[8] = standby ? 0.0 : command_[2] * cfg_.cmdAngVelScale;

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
        observations_[off]     = standby ? 0.0 : std::sin(2.0 * M_PI * step_);
        observations_[off + 1] = standby ? 1.0 : std::cos(2.0 * M_PI * step_);
        if (!standby)
        {
            step_ += (1.0 / cfg_.rlCtrlFreq) / cfg_.cycleTime;
            if (step_ >= 1.0) step_ -= std::floor(step_);
        }
    }
    if (cfg_.clipObs > 0.0) observations_ = observations_.cwiseMax(-cfg_.clipObs).cwiseMin(cfg_.clipObs);

    pi_common::pushHistory(histObs_, observations_, static_cast<size_t>(cfg_.frameStack), histInitialized_, cfg_.historyBackfill);
    pi_common::packObservationHistory(histObs_, cfg_.obsTermDims, cfg_.historyOrder == "term", obsInput_);
}

PolicyStepOutput PolicyCore::step(const InferCallback& inferFn, bool standby)
{
    if (standby && cfg_.standbyActionScale <= 0.0)
    {
        rawAction_.setZero();
        updateObservation(true);
        return {true, standingPose()};
    }

    updateObservation(standby);
    if (inferFn)
    {
        std::vector<float> rawOut(static_cast<size_t>(cfg_.numActions), 0.0f);
        if (!inferFn(obsInput_.data(), static_cast<int>(obsInput_.size()), rawOut.data(), cfg_.numActions) ||
            !std::all_of(rawOut.begin(), rawOut.end(), [](float v) { return std::isfinite(v); }))
        {
            return {false, {}};
        }
        for (int i = 0; i < cfg_.numActions; ++i)
        {
            rawAction_[i] = std::clamp(rawOut[static_cast<size_t>(i)], -cfg_.rawActionClip, cfg_.rawActionClip);
        }
    }

    PolicyStepOutput out{true, std::vector<double>(static_cast<size_t>(cfg_.numActions), 0.0)};
    const double scale = standby ? cfg_.standbyActionScale : cfg_.actionScale;
    for (int i = 0; i < cfg_.numActions; ++i)
    {
        const size_t idx = static_cast<size_t>(i);
        const size_t r = static_cast<size_t>(cfg_.policyToRbtMap[idx]);
        const double tgt = std::clamp((rawAction_[i] * scale + cfg_.defaultDofPos[idx]) * cfg_.jointDirection[idx],
                                      static_cast<double>(cfg_.clipOutputLower[r]),
                                      static_cast<double>(cfg_.clipOutputUpper[r]));
        if (!std::isfinite(tgt)) { out.ok = false; return out; }
        out.targetRbtPos[r] = tgt;
    }
    return out;
}

void PolicyCore::computePdTorques(const double* q, const double* dq, const double* tgt,
                                  int count, double kpScale, bool dampingOnly, double effortLimit, double* outTau) const
{
    const int n = std::min(count, cfg_.numActions);
    const double s = std::clamp(kpScale, 0.0, 1.0);
    for (int i = 0; i < n; ++i)
    {
        const size_t idx = static_cast<size_t>(i);
        double tau = dampingOnly ? (-cfg_.protectKd * dq[i])
                                 : ((cfg_.kp[idx] * s) * (std::clamp(tgt[i], -3.14, 3.14) - q[i]) - cfg_.kd[idx] * dq[i]);
        if (effortLimit > 0.0) tau = std::clamp(tau, -effortLimit, effortLimit);
        outTau[i] = tau;
    }
}

} // namespace pi_locomotion
