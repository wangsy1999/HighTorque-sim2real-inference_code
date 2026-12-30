// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#include "pi_locomotion_controller.h"
#include "pi_locomotion_policy.h"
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
#include <chrono>
#include <cmath>
#include <cstdio>
#include <iomanip>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace pi_locomotion
{
namespace
{

constexpr double kNearPoseTolRad = 0.35;
constexpr size_t kMaxJoints = 32;

PolicyConfig loadConfig(const Options& opts)
{
    PolicyConfig cfg = PolicyConfig::loadFromFile(opts.configFile);
    if (opts.hasDryRunOverride) cfg.dryRun = opts.dryRunOverride;
    return cfg;
}

class LocomotionController
{
public:
    LocomotionController(const Options& opts, std::unique_ptr<pi_common::PolicyBackend> backend)
        : configFile_(opts.configFile),
          cfg_(loadConfig(opts)),
          policyCore_(cfg_),
          backend_(backend ? std::move(backend) : pi_common::createDefaultPolicyBackend())
    {
        if (static_cast<size_t>(cfg_.numActions) > kMaxJoints)
            throw std::runtime_error("num_actions exceeds kMaxJoints");
        resetTraj_.configure(cfg_.numActions, cfg_.resetDuration);
        standingPose_ = policyCore_.standingPose();
        activeTarget_ = standingPose_;
        outputEnabled_ = !cfg_.dryRun;
    }

    ~LocomotionController() { stop(); }

    int checkPolicy()
    {
        std::string err;
        if (!backend_->load(cfg_.policyPath, cfg_.totalObsDim(), cfg_.numActions, &err))
        {
            std::fprintf(stderr, "CheckPolicy FAILED: %s\n", err.c_str());
            return 1;
        }
        policyCore_.resetHistory();
        policyCore_.updateJointState(standingPose_, std::vector<double>(static_cast<size_t>(cfg_.numActions), 0.0));
        policyCore_.updateImu(1, 0, 0, 0, 0, 0, 0);
        policyCore_.setCommand(0, 0, 0);

        const auto res = policyCore_.step([&](const float* obs, int os, float* out, int as) {
            return backend_->infer(obs, os, out, as);
        });
        backend_->release();
        if (!res.ok) return 1;

        std::printf("Policy OK: backend=%s, obs=%d, actions=%d, dt=%.4f s\nTargets (rad):",
                    backend_->backendName(), cfg_.totalObsDim(), cfg_.numActions, 1.0 / cfg_.rlCtrlFreq);
        for (double q : res.targetRbtPos) std::printf(" %.4f", q);
        std::printf("\n");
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
        if (!pi_common::setCurrentThreadRealtime(60, "pi_ctrl_50hz", &rtNote))
            log_.line() << "[WARN] " << rtNote << '\n';

        monitorPub_.init(cfg_.monitorHost, cfg_.monitorPort);
        baseStatusPub_.init("127.0.0.1", cfg_.busCtrlPort);
        inputHub_.start({cfg_.joyDevice,
                         {cfg_.cmdVelXMin, cfg_.cmdVelXMax, cfg_.cmdVelYMin, cfg_.cmdVelYMax,
                          cfg_.cmdVelYawMin, cfg_.cmdVelYawMax}});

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
            [this](const WorkerObs& obs, const Worker::Velocity& vel) {
                policyCore_.updateJointState(obs.q.data(), obs.dq.data(), obs.n);
                policyCore_.updateImu(obs.qw, obs.qx, obs.qy, obs.qz, obs.gx, obs.gy, obs.gz);
                policyCore_.setCommand(vel[0], vel[1], vel[2]);
                if (!policyCore_.stepInPlace(
                        [this](const float* in, int is, float* out, int as) { return backend_->infer(in, is, out, as); }))
                {
                    throw std::runtime_error("Non-finite policy target");
                }
                WorkerTarget tgt;
                tgt.n = cfg_.numActions;
                const auto& t = policyCore_.lastTarget();
                for (int i = 0; i < tgt.n; ++i) tgt.q[static_cast<size_t>(i)] = t[static_cast<size_t>(i)];
                return tgt;
            },
            [this]() { policyCore_.resetHistory(); },
            period,
            [this](const WorkerTarget& tgt) {
                if (directMotorOutput_.load(std::memory_order_acquire))
                    motorServo_.setTarget(tgt.q.data(), tgt.n);
            },
            50,
            "pi_policy");

        inputHub_.activateKeyboard();
        log_.line() << "Ready (" << (outputEnabled_ ? "REAL" : "DRY RUN")
                    << "). Dry: P -> wait -> R. Real: 9/Start -> P -> wait -> R. Space/Ctrl+C: stop.\n";

        auto cycle = pi_common::LoopScheduler<>::fromHz(cfg_.rlCtrlFreq);
        std::vector<pi_common::ControlEvent> events;
        double prevLoopSec = 0.0;
        lastRtLogSec_ = pi_common::monotonicNowSec();
        while (!shouldStop())
        {
            const double loopSec = pi_common::monotonicNowSec();
            if (prevLoopSec > 0.0)
            {
                const double dtMs = (loopSec - prevLoopSec) * 1e3;
                ++ctrlTicks_;
                ctrlPeriodSumMs_ += dtMs;
                if (dtMs > ctrlPeriodMaxMs_) ctrlPeriodMaxMs_ = dtMs;
            }
            prevLoopSec = loopSec;

            readState();
            inputHub_.pollEvents(state_ == PolicyState::RUNNING, cmdVel_.data(), events);
            for (const auto& ev : events)
            {
                handleEvent(ev);
                if (shouldStop()) break;
            }
            if (shouldStop()) break;
            updateTargets();
            publishTargets();
            maybeLogTiming(loopSec);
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
    };
    using Worker = pi_common::PolicyWorker<WorkerObs, WorkerTarget>;

    bool shouldStop() const { return quit_ || pi_common::stopRequested(); }

    void enterIdle()
    {
        directMotorOutput_.store(false, std::memory_order_release);
        if (policyWorker_) policyWorker_->pause();
        state_ = PolicyState::IDLE;
        cmdVel_ = {0, 0, 0};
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

        pi_common::MotorServoConfig scfg{
            cfg_.robotParamPath, cfg_.busCtrlPort,
            {cfg_.numActions, cfg_.mapIndex, cfg_.motorDirection},
            cfg_.kp, cfg_.kd, standingPose_, cfg_.pdCtrlFreq, cfg_.startupTimeout, cfg_.protectKd,
            cfg_.maxTiltRad, withProtection && cfg_.tiltProtectEnable, withProtection && cfg_.faultProtectEnable};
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
        for (int i = 0; sensorsFresh_ && i < cfg_.numActions; ++i)
        {
            const size_t idx = static_cast<size_t>(i);
            if (!std::isfinite(joint_.q[idx]) || !std::isfinite(joint_.dq[idx])) sensorsFresh_ = false;
        }

        if (motorServo_.consumeSafetyTripped())
        {
            log_.line() << "[ERROR] PD safety protection tripped; disarming.\n";
            disarm(false);
        }
        if (!sensorsFresh_ && outputEnabled_ && state_ != PolicyState::IDLE)
        {
            log_.line() << "[ERROR] Sensor stale during real output; disarming.\n";
            disarm(true);
        }
    }

    void disarm(bool damp)
    {
        const bool wasActive = motorServo_.isActive();
        enterIdle();
        outputEnabled_ = false;
        if (damp && wasActive) motorServo_.enterDamping(0.3);
        else                   motorServo_.relax();
    }

    void takeOver()
    {
        if (outputEnabled_) return;
        if (!inputHub_.isJoystickCentered()) { log_.line() << "[WARN] Center sticks before 9/Start handover.\n"; return; }
        if (!sensorsFresh_) { log_.line() << "[ERROR] Sensors not fresh; handover rejected.\n"; return; }
        enterIdle();
        motorServo_.clearSafetyTripped();
        motorServo_.enterDamping(0.0);
        outputEnabled_ = true;
        log_.line() << "[WARN] Output ENABLED (REAL). Damping wait; press P/X to reset.\n";
    }

    void beginReset()
    {
        if (!sensorsFresh_) { log_.line() << "[ERROR] Sensors not fresh; reset rejected.\n"; return; }
        enterIdle();
        const auto plan = resetTraj_.start(pi_common::monotonicNowSec(), joint_.q, standingPose_,
                                           cfg_.resetDuration, cfg_.maxResetSpeed);
        state_ = PolicyState::RESETTING;
        activeTarget_ = resetTraj_.startPos();
        log_.line() << "[INFO] Resetting (" << (outputEnabled_ ? "REAL" : "DRY") << ", "
                    << std::fixed << std::setprecision(2) << plan.durationSec << " s).\n";
    }

    void tryStartPolicy()
    {
        if (state_ != PolicyState::STANDBY) { log_.line() << "[WARN] Complete reset (STANDBY) first.\n"; return; }
        if (!inputHub_.isJoystickCentered()) { log_.line() << "[WARN] Center sticks before R/A policy entry.\n"; return; }
        if (outputEnabled_ && (!sensorsFresh_ || !pi_common::nearPose(joint_.q, standingPose_, kNearPoseTolRad)))
        {
            log_.line() << "[ERROR] Measured pose too far from standing pose (> 0.35 rad); re-run P reset.\n";
            return;
        }
        cmdVel_ = {0, 0, 0};
        activeTarget_ = standingPose_;
        state_ = PolicyState::RUNNING;
        directMotorOutput_.store(outputEnabled_, std::memory_order_release);
        if (policyWorker_) policyWorker_->begin(outputEnabled_);
        log_.line() << "[INFO] " << (outputEnabled_ ? "REAL" : "DRY") << " policy ON.\n";
    }

    void enterStandby()
    {
        directMotorOutput_.store(false, std::memory_order_release);
        state_ = PolicyState::STANDBY;
        cmdVel_ = {0, 0, 0};
        activeTarget_ = standingPose_;
        if (policyWorker_) policyWorker_->pause();
        log_.line() << "[INFO] State -> STANDBY.\n";
    }

    void handleEvent(const pi_common::ControlEvent& ev)
    {
        using A = pi_common::ControlAction;
        switch (ev.action)
        {
            case A::EnableReal:  takeOver(); break;
            case A::DisableReal: disarm(true); break;
            case A::Reset:       beginReset(); break;
            case A::ToggleRun:   if (state_ == PolicyState::STANDBY) tryStartPolicy(); else if (state_ == PolicyState::RUNNING) enterStandby(); break;
            case A::EmergencyStop:
                if (motorServo_.isActive()) motorServo_.enterDamping(0.0);
                quit_ = true;
                break;
            case A::SetVelocity:
                if (std::isfinite(ev.vx) && std::isfinite(ev.vy) && std::isfinite(ev.dyaw))
                {
                    cmdVel_ = {std::clamp(ev.vx, cfg_.cmdVelXMin, cfg_.cmdVelXMax),
                               std::clamp(ev.vy, cfg_.cmdVelYMin, cfg_.cmdVelYMax),
                               std::clamp(ev.dyaw, cfg_.cmdVelYawMin, cfg_.cmdVelYawMax)};
                }
                break;
            case A::None: break;
        }
    }

    void updateTargets()
    {
        if (state_ == PolicyState::IDLE) return;
        if (state_ == PolicyState::RESETTING)
        {
            const auto ev = resetTraj_.evaluate(pi_common::monotonicNowSec());
            if (ev.nonFiniteError) { disarm(true); return; }
            activeTarget_ = ev.targetPos;
            if (ev.completed)
            {
                state_ = PolicyState::STANDBY;
                log_.line() << "[INFO] Reset complete -> STANDBY.\n";
            }
            return;
        }
        if (state_ == PolicyState::STANDBY) { activeTarget_ = standingPose_; return; }
        if (!policyWorker_) return;

        WorkerObs obs;
        obs.n = cfg_.numActions;
        for (int i = 0; i < obs.n; ++i)
        {
            const size_t idx = static_cast<size_t>(i);
            obs.q[idx] = joint_.q[idx];
            obs.dq[idx] = joint_.dq[idx];
        }
        obs.qw = imu_.qw; obs.qx = imu_.qx; obs.qy = imu_.qy; obs.qz = imu_.qz;
        obs.gx = imu_.gxRadS; obs.gy = imu_.gyRadS; obs.gz = imu_.gzRadS;
        policyWorker_->submit(obs, cmdVel_);
        try
        {
            if (auto latest = policyWorker_->latest())
            {
                if (latest->completedAt != lastInferAt_)
                {
                    lastInferAt_ = latest->completedAt;
                    for (int i = 0; i < latest->target.n; ++i)
                        activeTarget_[static_cast<size_t>(i)] = latest->target.q[static_cast<size_t>(i)];
                    ++inferCount_;
                    inferSumMs_ += latest->inferMs;
                    if (latest->inferMs > inferMaxMs_) inferMaxMs_ = latest->inferMs;
                }
            }
        }
        catch (const std::exception& e)
        {
            log_.line() << "[ERROR] PolicyWorker fault: " << e.what() << '\n';
            if (outputEnabled_) disarm(true);
            else                enterStandby();
        }
    }

    void publishTargets()
    {
        if (joint_.received) monitorPub_.publishState(joint_.q, joint_.dq, joint_.tau);
        monitorPub_.publishEnable(outputEnabled_, policyStateToString(state_), cmdVel_[0], cmdVel_[1], cmdVel_[2]);
        publishBaseOledStatus();
        if (state_ == PolicyState::IDLE) return;
        monitorPub_.publishTarget(activeTarget_, policyStateToString(state_), !outputEnabled_);
        // During RUNNING with real output, PolicyWorker pushes targets directly to MotorServo on completion.
        if (outputEnabled_ && state_ != PolicyState::RUNNING && !motorServo_.setTarget(activeTarget_))
            disarm(true);
    }

    void maybeLogTiming(double nowSec)
    {
        if (state_ != PolicyState::RUNNING || (nowSec - lastRtLogSec_) < 5.0) return;
        lastRtLogSec_ = nowSec;
        const auto pd = motorServo_.consumeTimingStats();
        const double ctrlAvg = ctrlTicks_ ? (ctrlPeriodSumMs_ / static_cast<double>(ctrlTicks_)) : 0.0;
        const double inferAvg = inferCount_ ? (inferSumMs_ / static_cast<double>(inferCount_)) : 0.0;
        const double pdAvg = pd.ticks ? (pd.sumPeriodMs / static_cast<double>(pd.ticks)) : 0.0;
        log_.line() << "[RT] ctrl=" << std::fixed << std::setprecision(2) << ctrlAvg
                    << "ms(max " << ctrlPeriodMaxMs_ << ") | infer=" << inferAvg
                    << "ms(max " << inferMaxMs_ << ") | pd=" << pdAvg
                    << "ms(max " << pd.maxPeriodMs << ", overruns=" << pd.overruns << ")\n";
        ctrlTicks_ = 0; ctrlPeriodSumMs_ = 0.0; ctrlPeriodMaxMs_ = 0.0;
        inferCount_ = 0; inferSumMs_ = 0.0; inferMaxMs_ = 0.0;
    }

    void publishBaseOledStatus()
    {
        if (joint_.motorOnline.empty()) return;
        const double now = pi_common::monotonicNowSec();
        if ((now - lastOledPushSec_) < 0.2) return;
        lastOledPushSec_ = now;

        std::string msg = "motors ";
        msg.reserve(7 + joint_.motorOnline.size());
        for (uint8_t on : joint_.motorOnline) msg.push_back(on ? '1' : '0');
        baseStatusPub_.sendText(msg);
    }

    void stop()
    {
        directMotorOutput_.store(false, std::memory_order_release);
        if (policyWorker_) policyWorker_->pause();
        motorServo_.stopControlAndDamp();
        policyWorker_.reset();
        if (backend_) backend_->release();
        inputHub_.stop();
        imuFeed_.stop();
        motorServo_.shutdownBus();
    }

    std::string configFile_;
    PolicyConfig cfg_;
    PolicyCore policyCore_;
    std::unique_ptr<pi_common::PolicyBackend> backend_;
    pi_common::JointResetTrajectory resetTraj_;
    std::vector<double> standingPose_, activeTarget_;
    bool outputEnabled_{false}, sensorsFresh_{false}, quit_{false};
    std::atomic<bool> directMotorOutput_{false};
    PolicyState state_{PolicyState::IDLE};
    double lastOledPushSec_{0.0}, lastRtLogSec_{0.0};
    Worker::Clock::time_point lastInferAt_{};
    uint64_t ctrlTicks_{0}, inferCount_{0};
    double ctrlPeriodSumMs_{0.0}, ctrlPeriodMaxMs_{0.0}, inferSumMs_{0.0}, inferMaxMs_{0.0};
    std::array<double, 3> cmdVel_{0, 0, 0};
    pi_common::JointStateSnapshot joint_;
    pi_common::ImuSnapshot imu_;
    pi_common::AsyncLog log_;
    pi_common::MonitorPublisher monitorPub_;
    pi_common::UdpSender baseStatusPub_;
    pi_common::ImuFeed imuFeed_;
    pi_common::MotorServo motorServo_;
    pi_common::ControlInputHub inputHub_;
    std::unique_ptr<Worker> policyWorker_;
};

} // namespace

int runController(const Options& options, std::unique_ptr<pi_common::PolicyBackend> backend)
{
    pi_common::installSignalHandlers();
    if (options.mode == Mode::CheckJoystick)
    {
        const std::string dev = options.joyDeviceOverride.empty()
                                    ? PolicyConfig::loadFromFile(options.configFile).joyDevice
                                    : options.joyDeviceOverride;
        return pi_common::runJoystickCheck(dev, pi_common::g_stopRequested);
    }

    LocomotionController ctrl(options, std::move(backend));
    if (options.mode == Mode::CheckPolicy) return ctrl.checkPolicy();
    if (options.mode == Mode::ReadOnly)    return ctrl.checkReadOnly();
    return ctrl.run();
}

} // namespace pi_locomotion
