// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#include "pi_beyondmimic_policy.h"
#include "pi_common/config_utils.h"
#include "pi_common/control_safety.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <stdexcept>

namespace pi_beyondmimic
{
namespace
{

using pi_common::ConfigReader;

constexpr char kMagic[8] = {'B', 'M', 'O', 'T', 'I', 'O', 'N', '1'};
constexpr uint32_t kFormatVersion = 1;

} // namespace

const char* policyStateToString(PolicyState s)
{
    switch (s)
    {
        case PolicyState::IDLE:      return "IDLE";
        case PolicyState::RESETTING: return "RESETTING";
        case PolicyState::STANDBY:   return "STANDBY";
        case PolicyState::RUNNING:   return "RUNNING";
    }
    return "UNKNOWN";
}

MotionClip MotionClip::loadFromFile(const std::string& path)
{
    std::ifstream ifs(path, std::ios::binary);
    if (!ifs.is_open()) throw std::runtime_error("Cannot open motion file: " + path);

    char magic[8]{};
    uint32_t version = 0, numFrames = 0, numJoints = 0;
    float fps = 0.0f;
    ifs.read(magic, sizeof(magic));
    ifs.read(reinterpret_cast<char*>(&version), sizeof(version));
    ifs.read(reinterpret_cast<char*>(&numFrames), sizeof(numFrames));
    ifs.read(reinterpret_cast<char*>(&numJoints), sizeof(numJoints));
    ifs.read(reinterpret_cast<char*>(&fps), sizeof(fps));
    if (!ifs.good()) throw std::runtime_error("Truncated motion header: " + path);
    if (std::memcmp(magic, kMagic, sizeof(kMagic)) != 0 || version != kFormatVersion)
        throw std::runtime_error("Unsupported .bmotion header/version: " + path);
    if (numFrames == 0 || numJoints == 0 || !(fps > 0.0f) || !std::isfinite(fps))
        throw std::runtime_error("Invalid .bmotion dimensions/fps: " + path);

    MotionClip clip;
    clip.numFrames = numFrames;
    clip.numJoints = numJoints;
    clip.fps = fps;
    const size_t nJ = static_cast<size_t>(numFrames) * static_cast<size_t>(numJoints);
    const size_t nQ = static_cast<size_t>(numFrames) * 4u;
    const size_t nP = static_cast<size_t>(numFrames) * 3u;
    clip.jointPos.resize(nJ);
    clip.jointVel.resize(nJ);
    clip.anchorQuatWxyz.resize(nQ);
    clip.anchorPosW.resize(nP);

    ifs.read(reinterpret_cast<char*>(clip.jointPos.data()), static_cast<std::streamsize>(nJ * sizeof(float)));
    ifs.read(reinterpret_cast<char*>(clip.jointVel.data()), static_cast<std::streamsize>(nJ * sizeof(float)));
    ifs.read(reinterpret_cast<char*>(clip.anchorQuatWxyz.data()), static_cast<std::streamsize>(nQ * sizeof(float)));
    ifs.read(reinterpret_cast<char*>(clip.anchorPosW.data()), static_cast<std::streamsize>(nP * sizeof(float)));
    if (!ifs.good()) throw std::runtime_error("Truncated .bmotion payload: " + path);
    return clip;
}

BeyondMimicConfig BeyondMimicConfig::loadFromFile(const std::string& path)
{
    const auto r = ConfigReader::fromFile(path);

    BeyondMimicConfig cfg;
    r.read("num_actions", cfg.numActions);
    if (cfg.numActions <= 0) throw std::runtime_error("num_actions must be positive in " + path);
    const size_t n = static_cast<size_t>(cfg.numActions);

    r.read("reset_seconds", cfg.resetDuration);
    r.read("sim_dt", cfg.dt);
    r.read("decimation", cfg.decimation);
    r.read("pd_ctrl_freq", cfg.pdCtrlFreq);
    r.read("loop_motion", cfg.loopMotion);
    r.read("init_to_motion_start", cfg.initToMotionStart);
    cfg.policyPath = r.relPath("policy_path");
    cfg.motionPath = r.relPath("motion_path");

    r.readVec("joint_names", cfg.jointNames, n);
    r.readVec("joint_ids_map", cfg.policyToRbtMap, n);
    r.readVec("joint_direction", cfg.jointDirection, n);
    r.readVec("default_joint_pos", cfg.defaultDofPos, n);
    r.readVec("stiffness", cfg.kp, n);
    r.readVec("damping", cfg.kd, n);
    r.readVec("effort_limit", cfg.effortLimit, n);

    const auto act = r.sub("actions").sub("JointPositionAction");
    act.read("raw_clip", cfg.rawActionClip);
    act.readVec("scale", cfg.actionScale, n);
    act.readVec("clip_output_lower", cfg.clipOutputLower, n);
    act.readVec("clip_output_upper", cfg.clipOutputUpper, n);

    const auto obs = r.sub("observations");
    obs.read("clip", cfg.clipObs);
    obs.sub("base_ang_vel").read("scale", cfg.rbtAngVelScale);
    obs.sub("joint_pos_rel").read("scale", cfg.rbtLinPosScale);
    obs.sub("joint_vel_rel").read("scale", cfg.rbtLinVelScale);
    obs.sub("last_action").read("scale", cfg.lastActionScale);

    const auto hw = r.sub("hardware");
    cfg.robotParamPath = hw.relPath("robot_param_path");
    hw.read("joy_device", cfg.joyDevice);
    hw.readVec("map_index", cfg.mapIndex, n);
    hw.readVec("motor_direction", cfg.motorDirection, n);
    if (hw.has("urdf_offset")) hw.readVec("urdf_offset", cfg.urdfOffset, n);
    else cfg.urdfOffset.assign(n, 0.0);
    if (hw.has("aux_hold_joints"))
    {
        const YAML::Node node = hw.sub("aux_hold_joints").node();
        if (!node.IsSequence()) throw std::runtime_error("hardware.aux_hold_joints must be a sequence");
        for (size_t i = 0; i < node.size(); ++i)
        {
            ConfigReader item(node[i], "hardware.aux_hold_joints[" + std::to_string(i) + "]");
            BeyondMimicConfig::AuxHoldConfig aux;
            item.read("map_index", aux.motorIndex);
            item.read("motor_direction", aux.direction);
            item.read("target_pos", aux.targetPos);
            item.read("stiffness", aux.kp);
            item.read("damping", aux.kd);
            if (aux.motorIndex < 0 || (aux.direction != 1 && aux.direction != -1) || aux.kp < 0.0 || aux.kd < 0.0)
                throw std::runtime_error("Invalid hardware.aux_hold_joints entry " + std::to_string(i));
            cfg.auxHoldJoints.push_back(aux);
        }
    }
    hw.read("max_reset_speed", cfg.maxResetSpeed);
    hw.read("stop_kd", cfg.protectKd);
    hw.read("tilt_protect_enable", cfg.tiltProtectEnable);
    hw.read("max_tilt_rad", cfg.maxTiltRad);
    hw.read("fault_protect_enable", cfg.faultProtectEnable);
    hw.read("startup_timeout_s", cfg.startupTimeout);
    cfg.stateTimeout = hw.get<double>("state_timeout_ms") * 1e-3;

    const auto rt = r.sub("runtime");
    rt.read("dry_run", cfg.dryRun);
    rt.read("monitor_host", cfg.monitorHost);
    rt.readPort("monitor_port", cfg.monitorPort);
    rt.readPort("imu_udp_port", cfg.imuUdpPort);
    rt.readPort("bus_ctrl_port", cfg.busCtrlPort);

    cfg.rlCtrlFreq = 1.0 / (cfg.dt * static_cast<double>(cfg.decimation));
    cfg.validate();
    return cfg;
}

void BeyondMimicConfig::validate() const
{
    if (numActions <= 0 || dt <= 1e-6 || decimation <= 0 || pdCtrlFreq < 50.0)
        throw std::runtime_error("Invalid timing or dimension parameters in BeyondMimic config");
    if (rawActionClip <= 0.0f)
        throw std::runtime_error("raw_clip must be positive in BeyondMimic config");
    if (resetDuration <= 1e-3 || startupTimeout <= 0.1 || stateTimeout <= 0.01)
        throw std::runtime_error("Invalid timeout/reset_seconds in BeyondMimic config");
    if (monitorHost.empty() || monitorPort == 0 || imuUdpPort == 0 || busCtrlPort == 0)
        throw std::runtime_error("Invalid runtime transport settings in BeyondMimic config");

    const size_t n = static_cast<size_t>(numActions);
    std::string permErr;
    if (!pi_common::validateUniqueIndices(policyToRbtMap, n, &permErr))
        throw std::runtime_error("Invalid joint_ids_map: " + permErr);
    if (urdfOffset.size() != n)
        throw std::runtime_error("urdf_offset size must match num_actions");
    for (size_t i = 0; i < n; ++i)
    {
        if (kp[i] < 0.0 || kd[i] < 0.0 || effortLimit[i] <= 0.0)
            throw std::runtime_error("Invalid stiffness/damping/effort_limit at joint " + std::to_string(i));
        if (clipOutputLower[i] > clipOutputUpper[i])
            throw std::runtime_error("Reversed clip_output bounds at joint " + std::to_string(i));
        if (jointDirection[i] != 1 && jointDirection[i] != -1)
            throw std::runtime_error("joint_direction must be +1 or -1");
        if (motorDirection[i] != 1 && motorDirection[i] != -1)
            throw std::runtime_error("motor_direction must be +1 or -1");
    }
}

BeyondMimicCore::BeyondMimicCore(const BeyondMimicConfig& cfg, MotionClip motion)
    : cfg_(cfg), motion_(std::move(motion))
{
    cfg_.validate();
    if (motion_.empty() || static_cast<int>(motion_.numJoints) != cfg_.numActions)
        throw std::runtime_error("MotionClip dimensions do not match BeyondMimicConfig.num_actions");

    const int n = cfg_.numActions;
    robotJointPositions_ = Eigen::VectorXd::Zero(n);
    robotJointVelocities_ = Eigen::VectorXd::Zero(n);
    rawAction_ = Eigen::VectorXd::Zero(n);
    obsInput_.assign(static_cast<size_t>(cfg_.totalObsDim()), 0.0f);
    rawOut_.assign(static_cast<size_t>(n), 0.0f);
    targetOut_.assign(static_cast<size_t>(n), 0.0);
}

std::vector<double> BeyondMimicCore::standingPose() const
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

std::vector<double> BeyondMimicCore::motionStartPose() const
{
    std::vector<double> pose(static_cast<size_t>(cfg_.numActions), 0.0);
    for (int i = 0; i < cfg_.numActions; ++i)
    {
        const size_t idx = static_cast<size_t>(i);
        const size_t r = static_cast<size_t>(cfg_.policyToRbtMap[idx]);
        pose[r] = std::clamp(static_cast<double>(motion_.jointPos[idx]) * cfg_.jointDirection[idx],
                             static_cast<double>(cfg_.clipOutputLower[r]),
                             static_cast<double>(cfg_.clipOutputUpper[r]));
    }
    return pose;
}

void BeyondMimicCore::resetMotion()
{
    frameIndex_ = 0;
    rawAction_.setZero();
    std::fill(obsInput_.begin(), obsInput_.end(), 0.0f);
}

void BeyondMimicCore::updateJointState(const double* q, const double* dq, int count)
{
    const int n = std::min(count, cfg_.numActions);
    for (int i = 0; i < n; ++i)
    {
        robotJointPositions_[i] = q[i];
        robotJointVelocities_[i] = dq[i];
    }
}

void BeyondMimicCore::updateJointState(const std::vector<double>& q, const std::vector<double>& dq)
{
    updateJointState(q.data(), dq.data(), static_cast<int>(std::min({q.size(), dq.size(), static_cast<size_t>(cfg_.numActions)})));
}

void BeyondMimicCore::updateImu(double qw, double qx, double qy, double qz, double wx, double wy, double wz)
{
    if (!std::isfinite(qw) || !std::isfinite(qx) || !std::isfinite(qy) || !std::isfinite(qz) ||
        !std::isfinite(wx) || !std::isfinite(wy) || !std::isfinite(wz)) return;
    Eigen::Quaterniond q(qw, qx, qy, qz);
    if (q.squaredNorm() > 1e-12) baseQuat_ = q.normalized();
    pi_common::projectedGravityFromQuat(qw, qx, qy, qz,
                                        projectedGravity_[0], projectedGravity_[1], projectedGravity_[2]);
    baseAngVel_ << wx, wy, wz;
}

double BeyondMimicCore::currentTiltRad() const { return pi_common::tiltFromProjectedGravityZ(projectedGravity_.z()); }

bool BeyondMimicCore::isTiltTripped(double* tiltOut) const
{
    const double t = currentTiltRad();
    if (tiltOut) *tiltOut = t;
    return cfg_.tiltProtectEnable && (t > cfg_.maxTiltRad);
}

void BeyondMimicCore::buildObservation(uint32_t frameIdx)
{
    const int n = cfg_.numActions;
    const size_t qOff = static_cast<size_t>(frameIdx) * static_cast<size_t>(n);
    const size_t aOff = static_cast<size_t>(frameIdx) * 4u;

    // 1. motion command: [joint_pos(N), joint_vel(N)]
    for (int i = 0; i < n; ++i) obsInput_[static_cast<size_t>(i)] = motion_.jointPos[qOff + static_cast<size_t>(i)];
    for (int i = 0; i < n; ++i) obsInput_[static_cast<size_t>(n + i)] = motion_.jointVel[qOff + static_cast<size_t>(i)];

    // 2. motion_anchor_ori_b: first 2 columns of R(q_robot^-1 * q_motion), row-major
    Eigen::Quaterniond mQuat(motion_.anchorQuatWxyz[aOff], motion_.anchorQuatWxyz[aOff + 1],
                             motion_.anchorQuatWxyz[aOff + 2], motion_.anchorQuatWxyz[aOff + 3]);
    if (mQuat.squaredNorm() > 1e-12) mQuat.normalize();
    else mQuat.setIdentity();
    const Eigen::Matrix3d relR = (baseQuat_.conjugate() * mQuat).toRotationMatrix();
    const size_t oBase = static_cast<size_t>(2 * n);
    obsInput_[oBase + 0] = static_cast<float>(relR(0, 0));
    obsInput_[oBase + 1] = static_cast<float>(relR(0, 1));
    obsInput_[oBase + 2] = static_cast<float>(relR(1, 0));
    obsInput_[oBase + 3] = static_cast<float>(relR(1, 1));
    obsInput_[oBase + 4] = static_cast<float>(relR(2, 0));
    obsInput_[oBase + 5] = static_cast<float>(relR(2, 1));

    // 3. base_ang_vel (3)
    const size_t wBase = oBase + 6;
    obsInput_[wBase + 0] = static_cast<float>(baseAngVel_.x() * cfg_.rbtAngVelScale);
    obsInput_[wBase + 1] = static_cast<float>(baseAngVel_.y() * cfg_.rbtAngVelScale);
    obsInput_[wBase + 2] = static_cast<float>(baseAngVel_.z() * cfg_.rbtAngVelScale);

    // 4. joint_pos_rel (N), joint_vel_rel (N), last_action (N)
    const size_t pBase = wBase + 3;
    const size_t vBase = pBase + static_cast<size_t>(n);
    const size_t lBase = vBase + static_cast<size_t>(n);
    for (int i = 0; i < n; ++i)
    {
        const size_t idx = static_cast<size_t>(i);
        const int rbt = cfg_.policyToRbtMap[idx];
        obsInput_[pBase + idx] = static_cast<float>(
            (robotJointPositions_[rbt] * cfg_.jointDirection[idx] - cfg_.defaultDofPos[idx]) * cfg_.rbtLinPosScale);
        obsInput_[vBase + idx] = static_cast<float>(
            robotJointVelocities_[rbt] * cfg_.jointDirection[idx] * cfg_.rbtLinVelScale);
        obsInput_[lBase + idx] = static_cast<float>(rawAction_[i] * cfg_.lastActionScale);
    }

    if (cfg_.clipObs > 0.0)
    {
        const float lim = static_cast<float>(cfg_.clipObs);
        for (float& v : obsInput_) v = std::clamp(v, -lim, lim);
    }
}

bool BeyondMimicCore::stepInPlace(const InferCallback& inferFn, bool* motionFinishedOut)
{
    if (!inferFn) return false;
    const uint32_t fi = std::min(frameIndex_, motion_.numFrames - 1);
    buildObservation(fi);

    if (!inferFn(obsInput_.data(), static_cast<int>(obsInput_.size()), rawOut_.data(), cfg_.numActions) ||
        !std::all_of(rawOut_.begin(), rawOut_.end(), [](float v) { return std::isfinite(v); }))
    {
        return false;
    }

    for (int i = 0; i < cfg_.numActions; ++i)
    {
        const size_t idx = static_cast<size_t>(i);
        const size_t r = static_cast<size_t>(cfg_.policyToRbtMap[idx]);
        rawAction_[i] = std::clamp(rawOut_[idx], -cfg_.rawActionClip, cfg_.rawActionClip);
        targetOut_[r] = std::clamp(
            (rawAction_[i] * cfg_.actionScale[idx] + cfg_.defaultDofPos[idx]) * cfg_.jointDirection[idx],
            static_cast<double>(cfg_.clipOutputLower[r]),
            static_cast<double>(cfg_.clipOutputUpper[r]));
    }

    bool finished = false;
    if (frameIndex_ + 1 < motion_.numFrames)
    {
        ++frameIndex_;
    }
    else if (cfg_.loopMotion)
    {
        frameIndex_ = 0;
    }
    else
    {
        finished = true;
    }
    if (motionFinishedOut) *motionFinishedOut = finished;
    return true;
}

PolicyStepOutput BeyondMimicCore::step(const InferCallback& inferFn)
{
    bool finished = false;
    const uint32_t fi = std::min(frameIndex_, motion_.numFrames - 1);
    if (!stepInPlace(inferFn, &finished)) return {false, false, fi, {}};
    return {true, finished, fi, targetOut_};
}

} // namespace pi_beyondmimic
