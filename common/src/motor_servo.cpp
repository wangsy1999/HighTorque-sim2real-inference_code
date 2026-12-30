// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#include "pi_common/motor_servo.h"
#include "pi_common/control_safety.h"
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
    targetRbtVel_.assign(n, 0.0);
    targetRbtTau_.assign(n, 0.0);
    targetKp_.assign(n, 0.0);
    targetKd_.assign(n, 0.0);
    dynamicGains_ = false;
    useMitTarget_ = false;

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
    std::vector<double> initQ(n, 0.0), initDq(n, 0.0), initTau(n, 0.0);
    std::vector<uint8_t> initOnline;
    for (int a = 0; a < maxAttempts && !(externalQuit_ && externalQuit_->load()); ++a)
    {
        rb_->sendGetMotorStateCmd();
        if (readMappedMotorStates(*rb_, cfg_.jointMap, initQ, initDq, initTau, &initOnline)) { allValid = true; break; }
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
        latestState_.q = std::move(initQ);
        latestState_.dq = std::move(initDq);
        latestState_.tau = std::move(initTau);
        latestState_.motorOnline = std::move(initOnline);
        latestState_.timestampSec = monotonicNowSec();
        latestState_.received = true;
    }

    {
        std::lock_guard<std::mutex> lk(timingMutex_);
        timing_ = PdTimingStats{};
    }

    pdRunning_.store(true);
    pdThread_ = std::thread(&MotorServo::pdControlLoop, this);
    return true;
}

bool MotorServo::setTarget(const double* rbtTargets, int count)
{
    if (!rbtTargets || count < cfg_.jointMap.numJoints) return false;
    for (int i = 0; i < cfg_.jointMap.numJoints; ++i)
        if (!std::isfinite(rbtTargets[i])) return false;
    {
        std::lock_guard<std::mutex> lk(targetMutex_);
        for (int i = 0; i < cfg_.jointMap.numJoints; ++i)
        {
            targetRbtPos_[static_cast<size_t>(i)] = rbtTargets[i];
            targetRbtVel_[static_cast<size_t>(i)] = 0.0;
            targetRbtTau_[static_cast<size_t>(i)] = 0.0;
        }
        useMitTarget_ = false;
    }
    mode_.store(Mode::Active);
    return true;
}

bool MotorServo::setTarget(const std::vector<double>& rbtTargets)
{
    return setTarget(rbtTargets.data(), static_cast<int>(rbtTargets.size()));
}

bool MotorServo::setMitTarget(const double* rbtPos, const double* rbtVel, const double* rbtTau, int count,
                              const double* kp, const double* kd)
{
    if ((kp == nullptr) != (kd == nullptr)) return false;
    if (!rbtPos || !rbtVel || !rbtTau || count < cfg_.jointMap.numJoints) return false;
    for (int i = 0; i < cfg_.jointMap.numJoints; ++i)
    {
        if (kp && (!std::isfinite(kp[i]) || !std::isfinite(kd[i]) || kp[i] < 0 || kd[i] < 0))
            return false;
        if (!std::isfinite(rbtPos[i]) || !std::isfinite(rbtVel[i]) || !std::isfinite(rbtTau[i]))
            return false;
    }
    {
        std::lock_guard<std::mutex> lk(targetMutex_);
        for (int i = 0; i < cfg_.jointMap.numJoints; ++i)
        {
            const size_t idx = static_cast<size_t>(i);
            targetRbtPos_[idx] = rbtPos[i];
            targetRbtVel_[idx] = rbtVel[i];
            targetRbtTau_[idx] = rbtTau[i];
        }
        dynamicGains_ = kp != nullptr;
        if (dynamicGains_)
        {
            std::copy_n(kp, cfg_.jointMap.numJoints, targetKp_.begin());
            std::copy_n(kd, cfg_.jointMap.numJoints, targetKd_.begin());
        }
        useMitTarget_ = true;
    }
    mode_.store(Mode::Active);
    return true;
}

bool MotorServo::setMitTarget(const std::vector<double>& rbtPos,
                              const std::vector<double>& rbtVel,
                              const std::vector<double>& rbtTau)
{
    const int n = cfg_.jointMap.numJoints;
    if (static_cast<int>(rbtPos.size()) < n || static_cast<int>(rbtVel.size()) < n ||
        static_cast<int>(rbtTau.size()) < n)
    {
        return false;
    }
    return setMitTarget(rbtPos.data(), rbtVel.data(), rbtTau.data(), n);
}

void MotorServo::enterDamping(double durationSec)
{
    {
        std::lock_guard<std::mutex> lk(dampingMutex_);
        dampingUntilSec_ = (durationSec > 0.0) ? (monotonicNowSec() + durationSec) : 0.0;
        activeDampingKd_ = cfg_.protectKd;
    }
    mode_.store(Mode::Damping);
}

bool MotorServo::getLatestJointState(JointStateSnapshot& out) const
{
    std::lock_guard<std::mutex> lk(stateMutex_);
    out = latestState_;
    return latestState_.received;
}

PdTimingStats MotorServo::consumeTimingStats()
{
    std::lock_guard<std::mutex> lk(timingMutex_);
    const PdTimingStats snap = timing_;
    timing_ = PdTimingStats{};
    return snap;
}

std::string MotorServo::lastSafetyTripReason() const
{
    std::lock_guard<std::mutex> lk(tripReasonMutex_);
    return lastTripReason_;
}

void MotorServo::sendProtectDamping(double kdOverride)
{
    if (!rb_) return;
    const float kd = static_cast<float>(kdOverride > 0.0 ? kdOverride : cfg_.protectKd);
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
    std::string rtNote;
    if (!setCurrentThreadRealtime(80, "pi_pd_500hz", &rtNote))
        std::fprintf(stderr, "[WARN] %s\n", rtNote.c_str());

    const double nominalPeriodMs = 1000.0 / std::max(cfg_.pdCtrlFreq, 50.0);
    auto cycle = LoopScheduler<>::fromHz(std::max(cfg_.pdCtrlFreq, 50.0));
    Mode prevMode = Mode::Relaxed;
    double rampStartSec = 0.0;
    double prevTickSec = 0.0;
    const int n = cfg_.jointMap.numJoints;
    std::vector<double> rbtTarget(static_cast<size_t>(n), 0.0);
    std::vector<double> rbtVel(static_cast<size_t>(n), 0.0);
    std::vector<double> rbtTau(static_cast<size_t>(n), 0.0);
    std::vector<double> frameKp(n), frameKd(n), measuredDq(n);
    std::vector<double> measuredQ(static_cast<size_t>(n), 0.0);
    const bool hasJointLimits = (static_cast<int>(cfg_.jointPosLower.size()) == n &&
                                 static_cast<int>(cfg_.jointPosUpper.size()) == n);

    while (pdRunning_.load() && !(externalQuit_ && externalQuit_->load()))
    {
        const double tickStartSec = monotonicNowSec();
        if (prevTickSec > 0.0)
        {
            const double dtMs = (tickStartSec - prevTickSec) * 1e3;
            std::lock_guard<std::mutex> lk(timingMutex_);
            ++timing_.ticks;
            timing_.sumPeriodMs += dtMs;
            if (dtMs > timing_.maxPeriodMs) timing_.maxPeriodMs = dtMs;
            if (dtMs > nominalPeriodMs * 1.5) ++timing_.overruns;
        }
        prevTickSec = tickStartSec;

        bool fault = false;
        {
            std::lock_guard<std::mutex> lk(stateMutex_);
            readMappedMotorStates(*rb_, cfg_.jointMap, latestState_.q, latestState_.dq, latestState_.tau,
                                  &latestState_.motorOnline, &fault);
            latestState_.timestampSec = tickStartSec;
            latestState_.received = true;
            measuredQ = latestState_.q;
            measuredDq = latestState_.dq;
        }

        Mode mode = mode_.load();
        if (mode == Mode::Active)
        {
            bool limitTrip = false;
            int limitJoint = -1;
            double limitVal = 0.0;
            double limitLo = 0.0;
            double limitHi = 0.0;
            if (hasJointLimits)
            {
                for (int i = 0; i < n; ++i)
                {
                    const size_t idx = static_cast<size_t>(i);
                    if (measuredQ[idx] < cfg_.jointPosLower[idx] || measuredQ[idx] > cfg_.jointPosUpper[idx])
                    {
                        limitTrip = true;
                        limitJoint = i;
                        limitVal = measuredQ[idx];
                        limitLo = cfg_.jointPosLower[idx];
                        limitHi = cfg_.jointPosUpper[idx];
                        break;
                    }
                }
            }
            const double tiltRad = (cfg_.tiltProtectEnable && projGzFn_)
                                       ? tiltFromProjectedGravityZ(projGzFn_())
                                       : 0.0;
            const bool tiltTrip = cfg_.tiltProtectEnable && projGzFn_ && (tiltRad > cfg_.maxTiltRad);
            const bool faultTrip = cfg_.faultProtectEnable && fault;
            if (faultTrip || tiltTrip || limitTrip)
            {
                char reasonBuf[192];
                if (limitTrip)
                {
                    std::snprintf(reasonBuf, sizeof(reasonBuf),
                                  "joint[%d] limit (q=%.3f rad outside [%.3f, %.3f])",
                                  limitJoint, limitVal, limitLo, limitHi);
                }
                else if (tiltTrip)
                {
                    std::snprintf(reasonBuf, sizeof(reasonBuf),
                                  "tilt (%.3f rad / %.1f deg > max %.3f rad)",
                                  tiltRad, tiltRad * (180.0 / M_PI), cfg_.maxTiltRad);
                }
                else
                {
                    std::snprintf(reasonBuf, sizeof(reasonBuf), "motor fault");
                }
                {
                    std::lock_guard<std::mutex> lk(tripReasonMutex_);
                    lastTripReason_ = reasonBuf;
                }
                const double dur = (cfg_.protectionDuration > 0.0) ? cfg_.protectionDuration : 0.3;
                const double kdProt = (cfg_.protectionKd > 0.0) ? cfg_.protectionKd : cfg_.protectKd;
                {
                    std::lock_guard<std::mutex> lk(dampingMutex_);
                    dampingUntilSec_ = monotonicNowSec() + dur;
                    activeDampingKd_ = kdProt;
                }
                mode_.store(Mode::Damping);
                safetyTripped_.store(true);
                mode = Mode::Damping;
            }
        }

        if (mode == Mode::Active)
        {
            const double now = monotonicNowSec();
            if (prevMode != Mode::Active) rampStartSec = now;
            const double kpScale = std::clamp((now - rampStartSec) / 0.35, 0.0, 1.0);
            bool useMit = false, dynamicGains = false;
            {
                std::lock_guard<std::mutex> lk(targetMutex_);
                rbtTarget = targetRbtPos_;
                rbtVel = targetRbtVel_;
                rbtTau = targetRbtTau_;
                useMit = useMitTarget_;
                dynamicGains = useMit && dynamicGains_;
                if (dynamicGains)
                {
                    frameKp = targetKp_;
                    frameKd = targetKd_;
                }
            }
            for (int i = 0; i < n; ++i)
            {
                const size_t idx = static_cast<size_t>(i);
                const float mtrPos = static_cast<float>(
                    cfg_.jointMap.robotToMotorPos(i, std::clamp(rbtTarget[idx], -3.14, 3.14)));
                if (useMit)
                {
                    const double lim = (idx < cfg_.torqueLimit.size() && cfg_.torqueLimit[idx] > 0.0)
                                           ? cfg_.torqueLimit[idx]
                                           : 21.0;
                    double ff = std::clamp(rbtTau[idx], -lim, lim);
                    double kp = dynamicGains ? frameKp[idx] :
                        (cfg_.lowLevelPdEnable && idx < cfg_.kp.size() ? cfg_.kp[idx] : 0.0);
                    double kd = dynamicGains ? frameKd[idx] :
                        (cfg_.lowLevelPdEnable && idx < cfg_.kd.size() ? cfg_.kd[idx] : 0.0);
                    kp *= kpScale;
                    if (dynamicGains)
                    {
                        // Bound predicted effort at this sample, including motor-side feedback.
                        const double pd = kp * (std::clamp(rbtTarget[idx], -3.14, 3.14) - measuredQ[idx])
                                        + kd * (rbtVel[idx] - measuredDq[idx]);
                        const double effort = std::abs(ff + pd);
                        if (effort > lim)
                        {
                            const double scale = lim / effort;
                            ff *= scale;
                            kp *= scale;
                            kd *= scale;
                        }
                    }
                    const float mtrVel = static_cast<float>(cfg_.jointMap.robotToMotorVel(i, rbtVel[idx]));
                    const float mtrTau = static_cast<float>(cfg_.jointMap.robotToMotorTorque(i, ff));
                    rb_->motor(static_cast<size_t>(cfg_.jointMap.mapIndex[idx]))
                        ->setPosVelTqeKpKd(mtrPos, mtrVel, mtrTau, kp, kd);
                }
                else
                {
                    rb_->motor(static_cast<size_t>(cfg_.jointMap.mapIndex[idx]))
                        ->setPosVelTqeKpKd(mtrPos, 0, 0, static_cast<float>(cfg_.kp[idx] * kpScale),
                                           static_cast<float>(cfg_.kd[idx]));
                }
            }
            rb_->sendMotorCommands();
        }
        else if (mode == Mode::Damping)
        {
            double until = 0.0;
            double kdDamp = cfg_.protectKd;
            {
                std::lock_guard<std::mutex> lk(dampingMutex_);
                until = dampingUntilSec_;
                if (activeDampingKd_ > 0.0) kdDamp = activeDampingKd_;
            }
            sendProtectDamping(kdDamp);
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
