// Locomotion controller (modeled on g1_deploy/apps/dwaq/src/controller.cpp).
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

pi_common::JointMapConfig toJointMap(const PolicyConfig& cfg)
{
    pi_common::JointMapConfig jm{cfg.numActions, cfg.mapIndex, cfg.motorDirection};
    jm.validate();
    return jm;
}

PolicyConfig loadAndApplyOverrides(const Options& opts)
{
    PolicyConfig cfg = PolicyConfig::loadFromFile(opts.configFile);
    if (!opts.policyPathOverride.empty())  cfg.policyPath = opts.policyPathOverride;
    if (!opts.robotParamOverride.empty())  cfg.robotParamPath = opts.robotParamOverride;
    if (!opts.imuSourceOverride.empty())   cfg.imuSource = opts.imuSourceOverride;
    if (!opts.imuPortOverride.empty())     cfg.imuPort = opts.imuPortOverride;
    if (opts.imuBaudrateOverride > 0)      cfg.imuBaudrate = opts.imuBaudrateOverride;
    if (!opts.joyDeviceOverride.empty())   cfg.joyDevice = opts.joyDeviceOverride;
    if (opts.hasJoystickOverride)          cfg.enableJoystick = opts.joystickOverride;
    if (opts.hasDryRunOverride)            cfg.dryRun = opts.dryRunOverride;
    if (opts.hasAllowRealOverride)         cfg.allowRealOutput = opts.allowRealOverride;
    if (opts.hasAutoDryRunOverride)        cfg.autoDryRun = opts.autoDryRunOverride;
    if (opts.hasKeyboardOverride)          cfg.enableKeyboard = opts.keyboardOverride;
    if (opts.resetDurationOverride > 1e-3) cfg.resetDuration = opts.resetDurationOverride;
    if (!opts.monitorHostOverride.empty()) cfg.monitorHost = opts.monitorHostOverride;
    if (opts.monitorPortOverride > 0)      cfg.monitorPort = opts.monitorPortOverride;
    if (opts.cmdPortOverride > 0)          cfg.cmdPort = opts.cmdPortOverride;
    if (opts.imuUdpPortOverride > 0)       cfg.imuUdpPort = opts.imuUdpPortOverride;
    if (opts.busCtrlPortOverride > 0)      cfg.busCtrlPort = opts.busCtrlPortOverride;
    if (!cfg.allowRealOutput)              cfg.dryRun = true;
    cfg.validate();
    return cfg;
}

class LocomotionController
{
public:
    LocomotionController(const Options& opts, std::unique_ptr<pi_common::PolicyBackend> backend)
        : cfg_(loadAndApplyOverrides(opts)),
          policyCore_(cfg_),
          backend_(backend ? std::move(backend) : pi_common::createDefaultPolicyBackend())
    {
        resetTraj_.configure(cfg_.numActions, cfg_.resetDuration);
        standingPose_ = policyCore_.standingPose();
        activeTarget_ = standingPose_;
        outputEnabled_ = !cfg_.dryRun && cfg_.allowRealOutput;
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

        bool ok = false;
        const auto res = policyCore_.step([&](const float* obs, int os, float* out, int as) {
            return (ok = backend_->infer(obs, os, out, as));
        });
        backend_->release();
        if (!ok || !res.ok) return 1;

        std::printf("Policy OK: backend=%s, obs=%d, actions=%d, dt=%.4f s\nTargets (rad):",
                    backend_->backendName(), cfg_.totalObsDim(), cfg_.numActions, 1.0 / cfg_.rlCtrlFreq);
        for (double q : res.targetRbtPos) std::printf(" %.4f", q);
        std::printf("\n");
        return 0;
    }

    int checkReadOnly()
    {
        if (!startHardware(false)) return 1;
        const double tiltDeg = std::acos(std::clamp(-imu_.projGz, -1.0, 1.0)) * (180.0 / M_PI);
        std::printf("Read-only hardware check OK: %zu motors + IMU online (tilt=%.2f deg). Zero torque sent.\n",
                    motorServo_.motorCount(), tiltDeg);
        stop();
        return 0;
    }

    int run()
    {
        monitorPub_.init(cfg_.monitorHost, cfg_.monitorPort);
        inputHub_.start({cfg_.enableKeyboard, cfg_.enableJoystick, cfg_.joyVelEnable, cfg_.joyDevice,
                         cfg_.cmdPort, {cfg_.cmdVelXMin, cfg_.cmdVelXMax, cfg_.cmdVelYMin, cfg_.cmdVelYMax,
                                        cfg_.cmdVelYawMin, cfg_.cmdVelYawMax}});

        if (!startHardware(true)) { stop(); return 1; }

        std::string err;
        if (!backend_->load(cfg_.policyPath, cfg_.totalObsDim(), cfg_.numActions, &err))
        {
            log_.line() << "[ERROR] Failed to load policy (" << cfg_.policyPath << "): " << err << '\n';
            stop();
            return 1;
        }

        const auto period = std::chrono::duration_cast<Worker::Clock::duration>(
            std::chrono::duration<double>(1.0 / std::max(cfg_.rlCtrlFreq, 1.0)));
        policyWorker_ = std::make_unique<Worker>(
            [this](const WorkerObs& obs, const Worker::Velocity& vel) {
                policyCore_.updateJointState(obs.q, obs.dq);
                policyCore_.updateImu(obs.qw, obs.qx, obs.qy, obs.qz, obs.gx, obs.gy, obs.gz);
                policyCore_.setCommand(vel[0], vel[1], vel[2]);
                const auto res = policyCore_.step(
                    [this](const float* in, int is, float* out, int as) { return backend_->infer(in, is, out, as); },
                    obs.mode == PolicyState::STANDBY);
                if (!res.ok) throw std::runtime_error("Non-finite policy target");
                return res.targetRbtPos;
            },
            [this]() { policyCore_.resetHistory(); }, period);

        inputHub_.activateKeyboard();
        log_.line() << "Ready (" << (outputEnabled_ ? "REAL" : "DRY RUN")
                    << "). Dry: P -> wait -> R. Real: 9/Start -> P -> wait -> R. Space/Ctrl+C: stop.\n";
        if (!outputEnabled_ && cfg_.autoDryRun) beginReset();

        auto cycle = pi_common::LoopScheduler<>::fromHz(cfg_.rlCtrlFreq);
        std::vector<pi_common::ControlEvent> events;
        while (!quit_.load() && !pi_common::stopRequested())
        {
            readState();
            inputHub_.pollEvents(state_ == PolicyState::RUNNING, cmdVel_.data(), events);
            for (const auto& ev : events)
            {
                handleEvent(ev);
                if (quit_.load() || pi_common::stopRequested()) break;
            }
            if (quit_.load() || pi_common::stopRequested()) break;
            updateTargets();
            publishTargets();
            cycle.sleep();
        }

        monitorPub_.publishEnable(false, "STOPPED", 0, 0, 0);
        stop();
        return 0;
    }

private:
    struct WorkerObs
    {
        std::vector<double> q, dq;
        double qw{1}, qx{0}, qy{0}, qz{0}, gx{0}, gy{0}, gz{0};
        PolicyState mode{PolicyState::RUNNING};
    };
    using Worker = pi_common::PolicyWorker<WorkerObs, std::vector<double>>;

    bool startHardware(bool withProtection)
    {
        std::string err;
        pi_common::ImuFeedConfig imuCfg{cfg_.imuSource, cfg_.imuPort, cfg_.imuBaudrate, cfg_.imuUdpPort};
        auto relay = withProtection ? pi_common::ImuFeed::RelayCallback([this](const auto& s) { monitorPub_.publishImu(s); })
                                    : pi_common::ImuFeed::RelayCallback{};
        if (!imuFeed_.start(imuCfg, &pi_common::g_stopRequested, relay, &err))
        {
            std::fprintf(stderr, "[ERROR] %s\n", err.c_str());
            return false;
        }

        pi_common::MotorServoConfig scfg{
            cfg_.robotParamPath, cfg_.busCtrlPort, toJointMap(cfg_), cfg_.kp, cfg_.kd, standingPose_,
            cfg_.pdCtrlFreq, cfg_.startupTimeout, cfg_.protectKd, cfg_.maxTiltRad,
            withProtection && cfg_.tiltProtectEnable, withProtection && cfg_.faultProtectEnable};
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
        std::fprintf(stderr, "[ERROR] Timeout waiting for motor/IMU feedback.\n");
        return false;
    }

    bool sensorsFresh()
    {
        motorServo_.getLatestJointState(joint_);
        imuFeed_.getLatest(imu_);
        if (!joint_.received || !imu_.received) return false;
        const double now = pi_common::monotonicNowSec();
        if (now - joint_.timestampSec > cfg_.stateTimeout || now - imu_.timestampSec > cfg_.stateTimeout) return false;
        for (int i = 0; i < cfg_.numActions; ++i)
            if (!std::isfinite(joint_.q[static_cast<size_t>(i)]) || !std::isfinite(joint_.dq[static_cast<size_t>(i)]))
                return false;
        return std::isfinite(imu_.gxRadS) && std::isfinite(imu_.gyRadS) && std::isfinite(imu_.gzRadS);
    }

    void readState()
    {
        if (motorServo_.consumeSafetyTripped())
        {
            log_.line() << "[ERROR] PD safety protection tripped; disarming.\n";
            disarm(false);
        }
        if (!sensorsFresh() && outputEnabled_ && state_ != PolicyState::NOT_READY)
        {
            log_.line() << "[ERROR] Sensor stale during real output; disarming.\n";
            disarm(true);
        }
    }

    void disarm(bool damp)
    {
        const bool wasActive = motorServo_.isActive();
        if (policyWorker_) policyWorker_->pause();
        state_ = PolicyState::NOT_READY;
        hasTarget_ = false;
        cmdVel_ = {0, 0, 0};
        outputEnabled_ = false;
        if (damp && wasActive) motorServo_.enterDamping(0.3);
        else                   motorServo_.relax();
    }

    void takeOver()
    {
        if (!cfg_.allowRealOutput || outputEnabled_) return;
        if (!inputHub_.isJoystickCentered()) { log_.line() << "[WARN] Center sticks before 9/Start handover.\n"; return; }
        if (!sensorsFresh()) { log_.line() << "[ERROR] Sensors not fresh; handover rejected.\n"; return; }
        if (policyWorker_) policyWorker_->pause();
        state_ = PolicyState::NOT_READY;
        hasTarget_ = false;
        cmdVel_ = {0, 0, 0};
        motorServo_.clearSafetyTripped();
        motorServo_.enterDamping(0.0);
        outputEnabled_ = true;
        log_.line() << "[WARN] Output ENABLED (REAL). Damping wait; press P/X to reset.\n";
    }

    void beginReset()
    {
        if (!sensorsFresh()) { log_.line() << "[ERROR] Sensors not fresh; reset rejected.\n"; return; }
        if (policyWorker_) policyWorker_->pause();
        cmdVel_ = {0, 0, 0};
        const auto plan = resetTraj_.start(pi_common::monotonicNowSec(), joint_.q, standingPose_,
                                           cfg_.resetDuration, cfg_.maxResetSpeed);
        state_ = PolicyState::RESETTING;
        activeTarget_ = resetTraj_.startPos();
        hasTarget_ = true;
        if (outputEnabled_) motorServo_.setTarget(activeTarget_);
        log_.line() << "[INFO] Resetting (" << (outputEnabled_ ? "REAL" : "DRY") << ", "
                    << std::fixed << std::setprecision(2) << plan.durationSec << " s).\n";
    }

    void tryStartPolicy()
    {
        if (state_ != PolicyState::STANDBY) { log_.line() << "[WARN] Complete reset (STANDBY) first.\n"; return; }
        if (!inputHub_.isJoystickCentered()) { log_.line() << "[WARN] Center sticks before R/A policy entry.\n"; return; }
        if (outputEnabled_ && (!sensorsFresh() || !pi_common::nearPose(joint_.q, standingPose_, kNearPoseTolRad)))
        {
            log_.line() << "[ERROR] Measured pose too far from standing pose (> 0.35 rad); re-run P reset.\n";
            return;
        }
        cmdVel_ = {0, 0, 0};
        activeTarget_ = standingPose_;
        hasTarget_ = true;
        state_ = PolicyState::RUNNING;
        if (policyWorker_) policyWorker_->begin(outputEnabled_);
        log_.line() << "[INFO] " << (outputEnabled_ ? "REAL" : "DRY") << " policy ON.\n";
    }

    void enterStandby()
    {
        state_ = PolicyState::STANDBY;
        cmdVel_ = {0, 0, 0};
        activeTarget_ = standingPose_;
        hasTarget_ = true;
        if (policyWorker_)
        {
            if (cfg_.standbyActionScale > 0.0) policyWorker_->begin(outputEnabled_);
            else                               policyWorker_->pause();
        }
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
            case A::Run:         if (state_ != PolicyState::RUNNING) tryStartPolicy(); break;
            case A::Standby:     if (state_ == PolicyState::RUNNING) enterStandby(); break;
            case A::EmergencyStop:
                if (motorServo_.isActive()) motorServo_.enterDamping(0.0);
                quit_.store(true);
                break;
            case A::Quit: quit_.store(true); break;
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
        if (state_ == PolicyState::NOT_READY) { hasTarget_ = false; return; }
        if (state_ == PolicyState::RESETTING)
        {
            const auto ev = resetTraj_.evaluate(pi_common::monotonicNowSec());
            if (ev.nonFiniteError) { disarm(true); return; }
            activeTarget_ = ev.targetPos;
            hasTarget_ = true;
            if (ev.completed)
            {
                state_ = PolicyState::STANDBY;
                log_.line() << "[INFO] Reset complete -> STANDBY.\n";
                if (!outputEnabled_ && cfg_.autoDryRun) tryStartPolicy();
                else if (cfg_.standbyActionScale > 0.0 && policyWorker_) policyWorker_->begin(outputEnabled_);
            }
            return;
        }
        if (state_ == PolicyState::STANDBY && cfg_.standbyActionScale <= 0.0)
        {
            activeTarget_ = standingPose_;
            hasTarget_ = true;
            return;
        }
        if (!policyWorker_) return;

        policyWorker_->submit({joint_.q, joint_.dq, imu_.qw, imu_.qx, imu_.qy, imu_.qz,
                               imu_.gxRadS, imu_.gyRadS, imu_.gzRadS, state_}, cmdVel_);
        try
        {
            if (auto latest = policyWorker_->latest()) activeTarget_ = latest->target;
            hasTarget_ = true;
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
        if (cfg_.publishRbtState && joint_.received) monitorPub_.publishState(joint_.q, joint_.dq, joint_.tau);
        monitorPub_.publishEnable(outputEnabled_, policyStateToString(state_), cmdVel_[0], cmdVel_[1], cmdVel_[2]);
        if (!hasTarget_) return;
        monitorPub_.publishTarget(activeTarget_, policyStateToString(state_), !outputEnabled_);
        if (outputEnabled_ && !motorServo_.setTarget(activeTarget_)) disarm(true);
    }

    void stop()
    {
        if (policyWorker_) policyWorker_->pause();
        motorServo_.stopControlAndDamp();
        policyWorker_.reset();
        if (backend_) backend_->release();
        inputHub_.stop();
        imuFeed_.stop();
        motorServo_.shutdownBus();
    }

    PolicyConfig cfg_;
    PolicyCore policyCore_;
    std::unique_ptr<pi_common::PolicyBackend> backend_;
    pi_common::JointResetTrajectory resetTraj_;
    std::vector<double> standingPose_, activeTarget_;
    bool hasTarget_{false}, outputEnabled_{false};
    PolicyState state_{PolicyState::NOT_READY};
    std::array<double, 3> cmdVel_{0, 0, 0};
    pi_common::JointStateSnapshot joint_;
    pi_common::ImuSnapshot imu_;
    pi_common::AsyncLog log_;
    pi_common::MonitorPublisher monitorPub_;
    pi_common::ImuFeed imuFeed_;
    pi_common::MotorServo motorServo_;
    pi_common::ControlInputHub inputHub_;
    std::unique_ptr<Worker> policyWorker_;
    std::atomic<bool> quit_{false};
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
