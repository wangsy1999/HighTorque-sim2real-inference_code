#pragma once

#include "hightorque_hw/motor_driver.h"
#include "pi_common/joint_map.h"
#include "pi_common/udp_transport.h"

#include <atomic>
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
    uint16_t busCtrlPort{kDefaultBusCtrlUdpPort};
    JointMapConfig jointMap;
    std::vector<double> kp, kd, initialTargetRbtPos;
    double pdCtrlFreq{500.0}, startupTimeout{10.0}, protectKd{1.0}, maxTiltRad{0.80};
    bool tiltProtectEnable{true}, faultProtectEnable{false};
};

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
