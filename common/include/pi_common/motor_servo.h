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
};

// Read all mapped motor states into robot-order vectors; returns false if any reading is invalid.
inline bool readMappedMotorStates(hightorque_hw::MotorRobot& rb,
                                  const JointMapConfig& jm,
                                  std::vector<double>& q,
                                  std::vector<double>& dq,
                                  std::vector<double>& tau,
                                  bool* anyFaultOut = nullptr)
{
    const size_t n = static_cast<size_t>(jm.numJoints);
    if (q.size() != n) q.assign(n, 0.0);
    if (dq.size() != n) dq.assign(n, 0.0);
    if (tau.size() != n) tau.assign(n, 0.0);
    bool fault = false;
    bool valid = true;
    for (int i = 0; i < jm.numJoints; ++i)
    {
        const size_t idx = static_cast<size_t>(i);
        const auto ms = rb.motor(static_cast<size_t>(jm.mapIndex[idx]))->getState();
        if (ms.fault != 0) fault = true;
        if (!std::isfinite(ms.position) || std::abs(ms.position) > 900.0f) valid = false;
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

    bool setTarget(const std::vector<double>& rbtTargets);
    void enterDamping(double durationSec = 0.3);
    void relax() { mode_.store(Mode::Relaxed); }

    bool isActive() const { return mode_.load() == Mode::Active; }
    bool consumeSafetyTripped() { return safetyTripped_.exchange(false); }
    void clearSafetyTripped() { safetyTripped_.store(false); }
    bool getLatestJointState(JointStateSnapshot& out) const;
    size_t motorCount() const { return rb_ ? rb_->motorCount() : 0; }

private:
    enum class Mode { Relaxed = 0, Active = 1, Damping = 2 };

    void pdControlLoop();
    void sendProtectDamping();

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
    std::mutex dampingMutex_;
    double dampingUntilSec_{0.0};
};

} // namespace pi_common
