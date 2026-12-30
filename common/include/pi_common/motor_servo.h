// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#pragma once

#include "hightorque_hw/motor_driver.h"
#include "pi_common/joint_map.h"
#include "pi_common/udp_transport.h"

#include <atomic>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace pi_common
{

struct MotorServoConfig
{
    std::string robotParamFile;
    uint16_t busCtrlPort{0};
    JointMapConfig jointMap;
    std::vector<double> kp, kd, initialTargetRbtPos;
    double pdCtrlFreq{500.0}, startupTimeout{10.0}, protectKd{1.0}, maxTiltRad{0.80};
    bool tiltProtectEnable{true}, faultProtectEnable{false};
    // Optional MIT / extended safety parameters (trailing defaults preserve aggregate init).
    std::vector<double> torqueLimit;
    bool lowLevelPdEnable{false};
    std::vector<double> jointPosLower, jointPosUpper;
    double protectionKd{0.0};
    double protectionDuration{0.3};
};

struct PdTimingStats
{
    uint64_t ticks{0};
    uint64_t overruns{0};
    double sumPeriodMs{0.0};
    double maxPeriodMs{0.0};
};

// Single-pass motor read: fills robot-order q/dq/tau and optional hardware-order online flags (halves lock traffic).
inline bool readMappedMotorStates(hightorque_hw::MotorRobot& rb,
                                  const JointMapConfig& jm,
                                  std::vector<double>& q,
                                  std::vector<double>& dq,
                                  std::vector<double>& tau,
                                  std::vector<uint8_t>* motorOnlineOut = nullptr,
                                  bool* anyFaultOut = nullptr)
{
    const size_t n = static_cast<size_t>(jm.numJoints);
    if (q.size() != n) q.assign(n, 0.0);
    if (dq.size() != n) dq.assign(n, 0.0);
    if (tau.size() != n) tau.assign(n, 0.0);
    if (motorOnlineOut)
    {
        const size_t total = rb.motorCount();
        if (motorOnlineOut->size() != total) motorOnlineOut->assign(total, 0);
        else std::fill(motorOnlineOut->begin(), motorOnlineOut->end(), 0);
    }

    bool fault = false;
    bool valid = true;
    for (int i = 0; i < jm.numJoints; ++i)
    {
        const size_t idx = static_cast<size_t>(i);
        const size_t mIdx = static_cast<size_t>(jm.mapIndex[idx]);
        const auto ms = rb.motor(mIdx)->getState();
        const bool posOk = std::isfinite(ms.position) && std::abs(ms.position) <= 900.0f;
        if (ms.fault != 0) fault = true;
        if (!posOk) valid = false;
        if (motorOnlineOut && mIdx < motorOnlineOut->size())
            (*motorOnlineOut)[mIdx] = (posOk && ms.fault == 0) ? 1 : 0;
        q[idx] = jm.motorToRobotPos(i, static_cast<double>(ms.position));
        dq[idx] = jm.motorToRobotVel(i, static_cast<double>(ms.velocity));
        tau[idx] = jm.motorToRobotTorque(i, static_cast<double>(ms.torque));
    }
    if (anyFaultOut) *anyFaultOut = fault;
    return valid;
}

struct JointStateSnapshot
{
    bool received{false};
    double timestampSec{0.0};
    std::vector<double> q, dq, tau;
    std::vector<uint8_t> motorOnline;
};

class MotorServo
{
public:
    using ProjectedGravityZProvider = std::function<double()>;

    MotorServo() = default;
    ~MotorServo() { stop(); }
    MotorServo(const MotorServo&) = delete;
    MotorServo& operator=(const MotorServo&) = delete;

    bool start(const MotorServoConfig& cfg, std::atomic<bool>* externalQuit,
               ProjectedGravityZProvider projGzFn, std::string* errOut = nullptr);
    void stopControlAndDamp();
    void shutdownBus();
    void stop();

    bool setTarget(const double* rbtTargets, int count);
    bool setTarget(const std::vector<double>& rbtTargets);
    bool setMitTarget(const double* rbtPos, const double* rbtVel, const double* rbtTau, int count,
                      const double* kp = nullptr, const double* kd = nullptr);
    bool setMitTarget(const std::vector<double>& rbtPos,
                      const std::vector<double>& rbtVel,
                      const std::vector<double>& rbtTau);
    void enterDamping(double durationSec = 0.3);
    void relax() { mode_.store(Mode::Relaxed); }

    bool isActive() const { return mode_.load() == Mode::Active; }
    bool consumeSafetyTripped() { return safetyTripped_.exchange(false); }
    std::string lastSafetyTripReason() const;
    void clearSafetyTripped() { safetyTripped_.store(false); }
    bool getLatestJointState(JointStateSnapshot& out) const;
    PdTimingStats consumeTimingStats();
    size_t motorCount() const { return rb_ ? rb_->motorCount() : 0; }

private:
    enum class Mode { Relaxed = 0, Active = 1, Damping = 2 };

    void pdControlLoop();
    void sendProtectDamping(double kdOverride = 0.0);

    MotorServoConfig cfg_;
    std::unique_ptr<hightorque_hw::MotorRobot> rb_;
    ProjectedGravityZProvider projGzFn_;
    std::atomic<bool>* externalQuit_{nullptr};

    std::thread pdThread_;
    std::atomic<bool> pdRunning_{false}, safetyTripped_{false}, controlStopped_{false}, busShutDown_{false};
    std::atomic<Mode> mode_{Mode::Relaxed};
    bool acquiredBusFromBase_{false};

    mutable std::mutex stateMutex_;
    JointStateSnapshot latestState_;
    std::mutex targetMutex_;
    std::vector<double> targetRbtPos_;
    std::vector<double> targetRbtVel_;
    std::vector<double> targetRbtTau_;
    std::vector<double> targetKp_, targetKd_;
    bool dynamicGains_{false};
    bool useMitTarget_{false};
    std::mutex dampingMutex_;
    double dampingUntilSec_{0.0};
    double activeDampingKd_{0.0};
    std::mutex timingMutex_;
    PdTimingStats timing_;
    mutable std::mutex tripReasonMutex_;
    std::string lastTripReason_;
};

} // namespace pi_common
