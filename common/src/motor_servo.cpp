#include "pi_common/motor_servo.h"
#include "pi_common/loop_scheduler.h"
#include "pi_common/sys_utils.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>

namespace pi_common
{

bool MotorServo::start(const MotorServoConfig& cfg, std::atomic<bool>* externalQuit,
                       ProjectedGravityZProvider projGzFn, std::string* errOut)
{
    stop();
    cfg_ = cfg;
    cfg_.jointMap.validate();
    externalQuit_ = externalQuit;
    projGzFn_ = std::move(projGzFn);
    controlStopped_.store(false);
    busShutDown_.store(false);
    safetyTripped_.store(false);
    mode_.store(Mode::Relaxed);

    const size_t n = static_cast<size_t>(cfg_.jointMap.numJoints);
    if (cfg_.initialTargetRbtPos.size() != n)
    {
        if (errOut) *errOut = "MotorServo: initialTargetRbtPos size mismatch";
        return false;
    }
    targetRbtPos_ = cfg_.initialTargetRbtPos;

    std::string reply;
    if (!udpRequestReply(cfg_.busCtrlPort, "acquire", reply, 2500) || reply.rfind("ok:", 0) != 0)
    {
        if (errOut)
        {
            *errOut = "Failed to acquire motor bus from pi_base on UDP " + std::to_string(cfg_.busCtrlPort);
        }
        return false;
    }
    acquiredBusFromBase_ = true;
    std::this_thread::sleep_for(std::chrono::milliseconds(120));

    rb_ = std::make_unique<hightorque_hw::MotorRobot>();
    std::string err;
    if (!rb_->init(cfg_.robotParamFile, externalQuit_, &err) ||
        !cfg_.jointMap.validateMotorCount(rb_->motorCount(), &err))
    {
        if (errOut) *errOut = err;
        shutdownBus();
        return false;
    }

    const int maxAttempts = std::max(1, static_cast<int>(cfg_.startupTimeout * 100.0));
    bool allValid = false;
    for (int a = 0; a < maxAttempts && !(externalQuit_ && externalQuit_->load()); ++a)
    {
        rb_->sendGetMotorStateCmd();
        allValid = true;
        for (int i = 0; i < cfg_.jointMap.numJoints; ++i)
        {
            const auto ms = rb_->motor(static_cast<size_t>(cfg_.jointMap.mapIndex[static_cast<size_t>(i)]))->getState();
            if (!std::isfinite(ms.position) || std::abs(ms.position) > 900.0f) { allValid = false; break; }
        }
        if (allValid) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    if (!allValid)
    {
        if (errOut) *errOut = "Timeout waiting for valid motor feedback";
        shutdownBus();
        return false;
    }

    {
        std::lock_guard<std::mutex> lk(stateMutex_);
        latestState_.q.assign(n, 0.0);
        latestState_.dq.assign(n, 0.0);
        latestState_.tau.assign(n, 0.0);
        for (int i = 0; i < cfg_.jointMap.numJoints; ++i)
        {
            const size_t idx = static_cast<size_t>(i);
            const auto ms = rb_->motor(static_cast<size_t>(cfg_.jointMap.mapIndex[idx]))->getState();
            latestState_.q[idx] = cfg_.jointMap.motorToRobotPos(i, ms.position);
            latestState_.dq[idx] = cfg_.jointMap.motorToRobotVel(i, ms.velocity);
            latestState_.tau[idx] = cfg_.jointMap.motorToRobotTorque(i, ms.torque);
        }
        latestState_.timestampSec = monotonicNowSec();
        latestState_.received = true;
    }

    pdRunning_.store(true);
    pdThread_ = std::thread(&MotorServo::pdControlLoop, this);
    return true;
}

bool MotorServo::setTarget(const std::vector<double>& rbtTargets)
{
    if (rbtTargets.size() < static_cast<size_t>(cfg_.jointMap.numJoints)) return false;
    for (int i = 0; i < cfg_.jointMap.numJoints; ++i)
        if (!std::isfinite(rbtTargets[static_cast<size_t>(i)])) return false;
    {
        std::lock_guard<std::mutex> lk(targetMutex_);
        for (int i = 0; i < cfg_.jointMap.numJoints; ++i)
            targetRbtPos_[static_cast<size_t>(i)] = rbtTargets[static_cast<size_t>(i)];
    }
    mode_.store(Mode::Active);
    return true;
}

void MotorServo::enterDamping(double durationSec)
{
    {
        std::lock_guard<std::mutex> lk(dampingMutex_);
        dampingUntilSec_ = (durationSec > 0.0) ? (monotonicNowSec() + durationSec) : 0.0;
    }
    mode_.store(Mode::Damping);
}

bool MotorServo::getLatestJointState(JointStateSnapshot& out) const
{
    std::lock_guard<std::mutex> lk(stateMutex_);
    out = latestState_;
    return latestState_.received;
}

void MotorServo::sendProtectDamping()
{
    if (!rb_) return;
    const float kd = static_cast<float>(cfg_.protectKd);
    for (size_t i = 0; i < rb_->motorCount(); ++i) rb_->motor(i)->setPosVelTqeKpKd(0, 0, 0, 0, kd);
    rb_->sendMotorCommands();
}

void MotorServo::stopControlAndDamp()
{
    if (controlStopped_.exchange(true)) return;
    const Mode prev = mode_.load();
    const bool energized = (prev == Mode::Active || prev == Mode::Damping);
    pdRunning_.store(false);
    if (pdThread_.joinable()) pdThread_.join();

    if (rb_ && energized)
    {
        for (int i = 0; i < 40; ++i)
        {
            sendProtectDamping();
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    }
    if (rb_)
    {
        for (size_t i = 0; i < rb_->motorCount(); ++i) rb_->motor(i)->setPosVelTqeKpKd(0, 0, 0, 0, 0);
        rb_->sendMotorCommands();
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    mode_.store(Mode::Relaxed);
}

void MotorServo::shutdownBus()
{
    if (busShutDown_.exchange(true)) return;
    if (rb_) { rb_->shutdown(); rb_.reset(); }
    if (acquiredBusFromBase_)
    {
        std::string reply;
        udpRequestReply(cfg_.busCtrlPort, "release", reply, 500);
        acquiredBusFromBase_ = false;
    }
}

void MotorServo::stop() { stopControlAndDamp(); shutdownBus(); }

void MotorServo::pdControlLoop()
{
    auto cycle = LoopScheduler<>::fromHz(std::max(cfg_.pdCtrlFreq, 50.0));
    Mode prevMode = Mode::Relaxed;
    double rampStartSec = 0.0;
    const int n = cfg_.jointMap.numJoints;
    std::vector<double> rbtTarget(static_cast<size_t>(n), 0.0);

    while (pdRunning_.load() && !(externalQuit_ && externalQuit_->load()))
    {
        bool fault = false;
        {
            std::lock_guard<std::mutex> lk(stateMutex_);
            for (int i = 0; i < n; ++i)
            {
                const size_t idx = static_cast<size_t>(i);
                const auto ms = rb_->motor(static_cast<size_t>(cfg_.jointMap.mapIndex[idx]))->getState();
                if (ms.fault != 0) fault = true;
                latestState_.q[idx] = cfg_.jointMap.motorToRobotPos(i, ms.position);
                latestState_.dq[idx] = cfg_.jointMap.motorToRobotVel(i, ms.velocity);
                latestState_.tau[idx] = cfg_.jointMap.motorToRobotTorque(i, ms.torque);
            }
            latestState_.timestampSec = monotonicNowSec();
            latestState_.received = true;
        }

        Mode mode = mode_.load();
        if (mode == Mode::Active)
        {
            const bool tiltTrip = cfg_.tiltProtectEnable && projGzFn_ &&
                                  (std::acos(std::clamp(-projGzFn_(), -1.0, 1.0)) > cfg_.maxTiltRad);
            if ((cfg_.faultProtectEnable && fault) || tiltTrip)
            {
                enterDamping(0.3);
                safetyTripped_.store(true);
                mode = Mode::Damping;
            }
        }

        if (mode == Mode::Active)
        {
            const double now = monotonicNowSec();
            if (prevMode != Mode::Active) rampStartSec = now;
            const double kpScale = std::clamp((now - rampStartSec) / 0.35, 0.0, 1.0);
            {
                std::lock_guard<std::mutex> lk(targetMutex_);
                rbtTarget = targetRbtPos_;
            }
            for (int i = 0; i < n; ++i)
            {
                const size_t idx = static_cast<size_t>(i);
                const float mtrPos = static_cast<float>(
                    cfg_.jointMap.robotToMotorPos(i, std::clamp(rbtTarget[idx], -3.14, 3.14)));
                rb_->motor(static_cast<size_t>(cfg_.jointMap.mapIndex[idx]))
                    ->setPosVelTqeKpKd(mtrPos, 0, 0, static_cast<float>(cfg_.kp[idx] * kpScale),
                                       static_cast<float>(cfg_.kd[idx]));
            }
            rb_->sendMotorCommands();
        }
        else if (mode == Mode::Damping)
        {
            sendProtectDamping();
            double until = 0.0;
            {
                std::lock_guard<std::mutex> lk(dampingMutex_);
                until = dampingUntilSec_;
            }
            if (until > 0.0 && monotonicNowSec() >= until) mode_.store(Mode::Relaxed);
        }
        else
        {
            rb_->sendGetMotorStateCmd();
        }

        prevMode = mode;
        cycle.sleep();
    }
}

} // namespace pi_common
