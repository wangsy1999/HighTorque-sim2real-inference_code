// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#include "pi_beyondmimic_controller.h"
#include "pi_beyondmimic_policy.h"
#include "pi_common/async_log.h"
#include "pi_common/control_input.h"
#include "pi_common/control_safety.h"
#include "pi_common/control_signals.h"
#include "pi_common/imu_feed.h"
#include "pi_common/joint_map.h"
#include "pi_common/loop_scheduler.h"
#include "pi_common/monitor_publisher.h"
#include "pi_common/motor_servo.h"
#include "pi_common/policy_worker.h"
#include "pi_common/reset_trajectory.h"
#include "pi_common/sys_utils.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <iomanip>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace pi_beyondmimic
{
namespace
{

constexpr size_t kMaxJoints = 32;

BeyondMimicConfig loadConfig(const Options& opts)
{
    BeyondMimicConfig cfg = BeyondMimicConfig::loadFromFile(opts.configFile);
    if (opts.hasDryRunOverride) cfg.dryRun = opts.dryRunOverride;
    return cfg;
}

class BeyondMimicController
{
public:
    BeyondMimicController(const Options& opts, std::unique_ptr<pi_common::PolicyBackend> backend)
        : configFile_(opts.configFile),
          cfg_(loadConfig(opts)),
          core_(cfg_, MotionClip::loadFromFile(cfg_.motionPath)),
          backend_(backend ? std::move(backend) : pi_common::createDefaultPolicyBackend())
    {
        if (static_cast<size_t>(cfg_.numActions) > kMaxJoints)
            throw std::runtime_error("num_actions exceeds kMaxJoints");
        resetTraj_.configure(cfg_.numActions, cfg_.resetDuration);
        standbyPose_ = cfg_.initToMotionStart ? core_.motionStartPose() : core_.standingPose();
        standbyHwPose_.resize(static_cast<size_t>(cfg_.numActions));
        for (int i = 0; i < cfg_.numActions; ++i)
        {
            const size_t idx = static_cast<size_t>(i);
            standbyHwPose_[idx] = standbyPose_[idx] + cfg_.urdfOffset[idx];
        }
        activeTarget_ = standbyPose_;
        hwTargetBuf_.assign(static_cast<size_t>(cfg_.numActions), 0.0);
        outputEnabled_ = !cfg_.dryRun;
    }

    ~BeyondMimicController() { stop(); }

    int checkPolicy()
    {
        std::string err;
        if (!backend_->load(cfg_.policyPath, cfg_.totalObsDim(), cfg_.numActions, &err))
        {
            std::fprintf(stderr, "CheckPolicy FAILED: %s\n", err.c_str());
            return 1;
        }
        core_.resetMotion();
        core_.updateJointState(standbyPose_, std::vector<double>(static_cast<size_t>(cfg_.numActions), 0.0));
        core_.updateImu(1, 0, 0, 0, 0, 0, 0);

        const auto res = core_.step([&](const float* obs, int os, float* out, int as) {
            return backend_->infer(obs, os, out, as);
        });
        backend_->release();
        if (!res.ok) return 1;

        std::printf("BeyondMimic Policy OK: backend=%s, obs=%d, actions=%d, motion=%u frames @ %.1f Hz\n",
                    backend_->backendName(), cfg_.totalObsDim(), cfg_.numActions,
                    core_.motion().numFrames, core_.motion().fps);
        return 0;
    }

    int checkReadOnly()
    {
        if (!startHardware(false)) return 1;
        const double tiltDeg = pi_common::tiltFromProjectedGravityZ(imu_.projGz) * (180.0 / M_PI);
        std::printf("Read-only hardware check OK: %zu motors + IMU online (tilt=%.2f deg). Zero torque sent.\n",
                    motorServo_.motorCount(), tiltDeg);
        return 0;
    }

    int run()
    {
        std::string rtNote;
        if (!pi_common::lockProcessMemory(&rtNote))
            log_.line() << "[WARN] " << rtNote << '\n';
        if (!pi_common::setCurrentThreadRealtime(60, "pi_bm_50hz", &rtNote))
            log_.line() << "[WARN] " << rtNote << '\n';

        monitorPub_.init(cfg_.monitorHost, cfg_.monitorPort);
        inputHub_.start({cfg_.joyDevice, {-1.0, 1.0, -1.0, 1.0, -1.0, 1.0}});

        if (!startHardware(true)) return 1;

        std::string err;
        if (!backend_->load(cfg_.policyPath, cfg_.totalObsDim(), cfg_.numActions, &err))
        {
            log_.line() << "[ERROR] Failed to load policy (" << cfg_.policyPath << "): " << err << '\n';
            return 1;
        }

        const auto period = std::chrono::duration_cast<Worker::Clock::duration>(
            std::chrono::duration<double>(1.0 / std::max(cfg_.rlCtrlFreq, 1.0)));
        policyWorker_ = std::make_unique<Worker>(
            [this](const WorkerObs& obs, const Worker::Velocity&) {
                core_.updateJointState(obs.q.data(), obs.dq.data(), obs.n);
                core_.updateImu(obs.qw, obs.qx, obs.qy, obs.qz, obs.gx, obs.gy, obs.gz);
                bool finished = false;
                if (!core_.stepInPlace(
                        [this](const float* in, int is, float* out, int as) {
                            return backend_->infer(in, is, out, as);
                        },
                        &finished))
                {
                    throw std::runtime_error("Non-finite BeyondMimic target");
                }
                WorkerTarget tgt;
                tgt.n = cfg_.numActions;
                tgt.finished = finished;
                const auto& t = core_.lastTarget();
                for (int i = 0; i < tgt.n; ++i) tgt.q[static_cast<size_t>(i)] = t[static_cast<size_t>(i)];
                return tgt;
            },
            [this]() { core_.resetMotion(); },
            period,
            [this](const WorkerTarget& tgt) {
                if (directMotorOutput_.load(std::memory_order_acquire))
                    sendHwTarget(tgt.q.data(), tgt.n);
            },
            50,
            "pi_bm_policy");

        inputHub_.activateKeyboard();
        log_.line() << "=== Pi Plus BeyondMimic Control Started (" << backend_->backendName()
                    << ", mode=" << (outputEnabled_ ? "REAL" : "DRY RUN")
                    << ", motion=" << core_.motion().numFrames << " frames, loop="
                    << (cfg_.loopMotion ? "on" : "off") << ") ===\n"
                    << "Controls: 9/Start=enable | 0=dry-run | P=stand/reset | D/R/A=dance (once -> return to stand) | Space/Ctrl+C=stop\n";

        auto cycle = pi_common::LoopScheduler<>::fromHz(cfg_.rlCtrlFreq);
        std::vector<pi_common::ControlEvent> events;
        const double dummyVel[3]{0.0, 0.0, 0.0};
        while (!shouldStop())
        {
            readState();
            inputHub_.pollEvents(state_ == PolicyState::RUNNING, dummyVel, events);
            const char rawKey = inputHub_.lastKey();
            if (rawKey == 'd' || rawKey == 'D')
            {
                events.push_back({pi_common::ControlAction::ToggleRun, 0.0, 0.0, 0.0});
            }
            for (const auto& ev : events)
            {
                handleEvent(ev);
                if (shouldStop()) break;
            }
            if (shouldStop()) break;
            updateTargets();
            publishMonitor();
            cycle.sleep();
        }

        monitorPub_.publishEnable(false, "STOPPED", 0, 0, 0);
        return 0;
    }

private:
    struct WorkerObs
    {
        std::array<double, kMaxJoints> q{}, dq{};
        int n{0};
        double qw{1}, qx{0}, qy{0}, qz{0}, gx{0}, gy{0}, gz{0};
    };
    struct WorkerTarget
    {
        std::array<double, kMaxJoints> q{};
        int n{0};
        bool finished{false};
    };
    using Worker = pi_common::PolicyWorker<WorkerObs, WorkerTarget>;

    bool shouldStop() const { return quit_ || pi_common::stopRequested(); }

    void enterIdle()
    {
        directMotorOutput_.store(false, std::memory_order_release);
        if (policyWorker_) policyWorker_->pause();
        state_ = PolicyState::IDLE;
    }

    bool startHardware(bool withProtection)
    {
        std::string err;
        if (!pi_common::ensureBaseRunning(configFile_, cfg_.busCtrlPort, &err))
        {
            std::fprintf(stderr, "[ERROR] %s\n", err.c_str());
            return false;
        }
        if (!imuFeed_.start(cfg_.imuUdpPort, &pi_common::g_stopRequested, &err))
        {
            std::fprintf(stderr, "[ERROR] %s\n", err.c_str());
            return false;
        }

        std::vector<pi_common::AuxHoldJoint> auxHold;
        auxHold.reserve(cfg_.auxHoldJoints.size());
        for (const auto& a : cfg_.auxHoldJoints)
        {
            auxHold.push_back({a.motorIndex, a.direction, a.targetPos, a.kp, a.kd});
        }
        pi_common::MotorServoConfig scfg{
            cfg_.robotParamPath, cfg_.busCtrlPort,
            {cfg_.numActions, cfg_.mapIndex, cfg_.motorDirection},
            cfg_.kp, cfg_.kd, standbyHwPose_, cfg_.pdCtrlFreq, cfg_.startupTimeout, cfg_.protectKd,
            cfg_.maxTiltRad, withProtection && cfg_.tiltProtectEnable, withProtection && cfg_.faultProtectEnable,
            std::move(auxHold)};
        auto tiltFn = withProtection ? pi_common::MotorServo::ProjectedGravityZProvider(
                                           [this]() { return imuFeed_.latestProjectedGravityZ(); })
                                     : pi_common::MotorServo::ProjectedGravityZProvider{};
        if (!motorServo_.start(scfg, &pi_common::g_stopRequested, tiltFn, &err))
        {
            std::fprintf(stderr, "[ERROR] %s\n", err.c_str());
            return false;
        }

        const int ticks = std::max(1, static_cast<int>(cfg_.startupTimeout * 100.0));
        for (int i = 0; i < ticks && !pi_common::stopRequested(); ++i)
        {
            if (motorServo_.getLatestJointState(joint_) && imuFeed_.getLatest(imu_)) return true;
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        std::fprintf(stderr, "[ERROR] Timeout waiting for motor/IMU feedback (check /tmp/pi_base.log).\n");
        return false;
    }

    void readState()
    {
        motorServo_.getLatestJointState(joint_);
        imuFeed_.getLatest(imu_);
        const double now = pi_common::monotonicNowSec();
        sensorsFresh_ = joint_.received && imu_.received &&
                        (now - joint_.timestampSec <= cfg_.stateTimeout) &&
                        (now - imu_.timestampSec <= cfg_.stateTimeout);
        if (joint_.received)
        {
            jointUrdfQ_.resize(static_cast<size_t>(cfg_.numActions));
            for (int i = 0; i < cfg_.numActions; ++i)
            {
                const size_t idx = static_cast<size_t>(i);
                jointUrdfQ_[idx] = joint_.q[idx] - cfg_.urdfOffset[idx];
            }
            core_.updateJointState(jointUrdfQ_, joint_.dq);
        }
        if (imu_.received)
            core_.updateImu(imu_.qw, imu_.qx, imu_.qy, imu_.qz, imu_.gxRadS, imu_.gyRadS, imu_.gzRadS);
    }

    void handleEvent(const pi_common::ControlEvent& ev)
    {
        using pi_common::ControlAction;
        if (ev.action == ControlAction::EmergencyStop)
        {
            log_.line() << "[E-STOP] Emergency stop requested\n";
            quit_ = true;
            if (outputEnabled_) motorServo_.enterDamping(0.3);
            enterIdle();
        }
        else if (ev.action == ControlAction::EnableReal && !outputEnabled_)
        {
            outputEnabled_ = true;
            enterIdle();
            log_.line() << "[MODE] REAL output enabled (press P to reset)\n";
        }
        else if (ev.action == ControlAction::DisableReal && outputEnabled_)
        {
            outputEnabled_ = false;
            motorServo_.enterDamping(0.3);
            enterIdle();
            log_.line() << "[MODE] Switched to DRY-RUN (motors damping -> relaxed)\n";
        }
        else if (ev.action == ControlAction::Reset)
        {
            if (!sensorsFresh_)
            {
                log_.line() << "[WARN] Sensors stale; ignoring reset\n";
                return;
            }
            enterIdle();
            const auto plan = resetTraj_.start(pi_common::monotonicNowSec(), jointUrdfQ_, standbyPose_,
                                               cfg_.resetDuration, cfg_.maxResetSpeed);
            state_ = PolicyState::RESETTING;
            log_.line() << "[STATE] RESETTING -> STANDBY (" << std::fixed << std::setprecision(2)
                        << plan.durationSec << "s)\n";
        }
        else if (ev.action == ControlAction::ToggleRun)
        {
            if (state_ == PolicyState::STANDBY)
            {
                if (!sensorsFresh_ || core_.isTiltTripped())
                {
                    log_.line() << "[WARN] Cannot start RUNNING (stale sensors or tilted)\n";
                    return;
                }
                core_.resetMotion();
                directMotorOutput_.store(outputEnabled_, std::memory_order_release);
                if (policyWorker_) policyWorker_->begin(outputEnabled_);
                state_ = PolicyState::RUNNING;
                log_.line() << "[STATE] DANCING (" << core_.motion().numFrames << " frames -> return to stand)\n";
            }
            else if (state_ == PolicyState::RUNNING)
            {
                beginReturnToStand("paused");
            }
        }
    }

    void beginReturnToStand(const char* reason)
    {
        directMotorOutput_.store(false, std::memory_order_release);
        if (policyWorker_) policyWorker_->pause();
        const auto& fromPose = (jointUrdfQ_.size() == static_cast<size_t>(cfg_.numActions))
                                   ? jointUrdfQ_
                                   : activeTarget_;
        const auto plan = resetTraj_.start(pi_common::monotonicNowSec(), fromPose, standbyPose_,
                                           std::min(cfg_.resetDuration, 1.5), cfg_.maxResetSpeed);
        state_ = PolicyState::RESETTING;
        log_.line() << "[STATE] Returning to stand (" << reason << ", "
                    << std::fixed << std::setprecision(2) << plan.durationSec << "s)\n";
    }

    void updateTargets()
    {
        if (motorServo_.consumeSafetyTripped())
        {
            enterIdle();
            log_.line() << "[SAFETY] MotorServo protection tripped -> IDLE (motors damped)\n";
            return;
        }
        if (state_ == PolicyState::RESETTING)
        {
            const auto ev = resetTraj_.evaluate(pi_common::monotonicNowSec());
            if (ev.nonFiniteError)
            {
                log_.line() << "[ERROR] Non-finite reset target -> IDLE\n";
                enterIdle();
                return;
            }
            activeTarget_ = ev.targetPos;
            if (outputEnabled_) sendHwTarget(activeTarget_.data(), cfg_.numActions);
            if (ev.completed)
            {
                state_ = PolicyState::STANDBY;
                log_.line() << "[STATE] STANDBY (standing; press D/R/A to dance)\n";
            }
        }
        else if (state_ == PolicyState::STANDBY)
        {
            activeTarget_ = standbyPose_;
            if (outputEnabled_) sendHwTarget(activeTarget_.data(), cfg_.numActions);
        }
        else if (state_ == PolicyState::RUNNING)
        {
            if (!sensorsFresh_ || core_.isTiltTripped())
            {
                if (outputEnabled_) motorServo_.enterDamping(0.3);
                enterIdle();
                log_.line() << "[SAFETY] Tilt or stale sensor trip -> IDLE\n";
                return;
            }
            WorkerObs obs;
            obs.n = cfg_.numActions;
            for (int i = 0; i < obs.n; ++i)
            {
                obs.q[static_cast<size_t>(i)] = jointUrdfQ_[static_cast<size_t>(i)];
                obs.dq[static_cast<size_t>(i)] = joint_.dq[static_cast<size_t>(i)];
            }
            obs.qw = imu_.qw; obs.qx = imu_.qx; obs.qy = imu_.qy; obs.qz = imu_.qz;
            obs.gx = imu_.gxRadS; obs.gy = imu_.gyRadS; obs.gz = imu_.gzRadS;
            if (policyWorker_)
            {
                policyWorker_->submit(obs, {0.0, 0.0, 0.0});
                try
                {
                    if (auto res = policyWorker_->latest())
                    {
                        for (int i = 0; i < res->target.n; ++i)
                            activeTarget_[static_cast<size_t>(i)] = res->target.q[static_cast<size_t>(i)];
                        if (res->target.finished)
                        {
                            beginReturnToStand("dance finished");
                        }
                    }
                }
                catch (const std::exception& e)
                {
                    log_.line() << "[ERROR] PolicyWorker: " << e.what() << " -> IDLE\n";
                    if (outputEnabled_) motorServo_.enterDamping(0.3);
                    enterIdle();
                }
            }
        }
    }

    void publishMonitor()
    {
        if (imu_.received)
        {
            hightorque_hw::ImuSample s;
            s.qw = imu_.qw; s.qx = imu_.qx; s.qy = imu_.qy; s.qz = imu_.qz;
            s.gxRadS = imu_.gxRadS; s.gyRadS = imu_.gyRadS; s.gzRadS = imu_.gzRadS;
            s.axMS2 = imu_.axMS2; s.ayMS2 = imu_.ayMS2; s.azMS2 = imu_.azMS2;
            monitorPub_.publishImu(s);
        }
        if (joint_.received) monitorPub_.publishState(joint_.q, joint_.dq, joint_.tau);
        const char* stName = policyStateToString(state_);
        monitorPub_.publishEnable(outputEnabled_, stName, 0.0, 0.0, 0.0);
        if (state_ != PolicyState::IDLE) monitorPub_.publishTarget(activeTarget_, stName, !outputEnabled_);
    }

    void sendHwTarget(const double* urdfQ, int n)
    {
        for (int i = 0; i < n; ++i)
        {
            const size_t idx = static_cast<size_t>(i);
            hwTargetBuf_[idx] = urdfQ[i] + cfg_.urdfOffset[idx];
        }
        motorServo_.setTarget(hwTargetBuf_.data(), n);
    }

    void stop()
    {
        directMotorOutput_.store(false, std::memory_order_release);
        policyWorker_.reset();
        motorServo_.stop();
        inputHub_.stop();
        imuFeed_.stop();
        backend_->release();
    }

    std::string configFile_;
    BeyondMimicConfig cfg_;
    BeyondMimicCore core_;
    std::unique_ptr<pi_common::PolicyBackend> backend_;
    pi_common::AsyncLog log_;
    pi_common::ImuFeed imuFeed_;
    pi_common::MotorServo motorServo_;
    pi_common::ControlInputHub inputHub_;
    pi_common::MonitorPublisher monitorPub_;
    pi_common::JointResetTrajectory resetTraj_;
    std::unique_ptr<Worker> policyWorker_;
    std::atomic<bool> directMotorOutput_{false};
    pi_common::ImuSnapshot imu_;
    pi_common::JointStateSnapshot joint_;
    bool sensorsFresh_{false};
    bool quit_{false};
    PolicyState state_{PolicyState::IDLE};
    std::vector<double> standbyPose_;
    std::vector<double> standbyHwPose_;
    std::vector<double> jointUrdfQ_;
    std::vector<double> hwTargetBuf_;
    std::vector<double> activeTarget_;
    bool outputEnabled_{false};
};

} // namespace

int runController(const Options& options, std::unique_ptr<pi_common::PolicyBackend> backend)
{
    BeyondMimicController ctrl(options, std::move(backend));
    if (options.mode == Mode::CheckPolicy) return ctrl.checkPolicy();
    if (options.mode == Mode::ReadOnly)    return ctrl.checkReadOnly();
    if (options.mode == Mode::CheckJoystick)
    {
        const std::string dev = options.joyDeviceOverride.empty()
                                    ? BeyondMimicConfig::loadFromFile(options.configFile).joyDevice
                                    : options.joyDeviceOverride;
        return pi_common::runJoystickCheck(dev, pi_common::g_stopRequested);
    }
    return ctrl.run();
}

} // namespace pi_beyondmimic
