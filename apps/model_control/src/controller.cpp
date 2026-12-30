// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#include "pi_model_control_controller.h"
#include "pi_model_control_config.h"

#include "api/zjt_pi_runtime.hpp"
#include "hightorque_hw/joystick_input.h"
#include "pi_common/async_log.h"
#include "pi_common/control_input.h"
#include "pi_common/control_safety.h"
#include "pi_common/control_signals.h"
#include "pi_common/imu_feed.h"
#include "pi_common/keyboard.h"
#include "pi_common/loop_scheduler.h"
#include "pi_common/monitor_publisher.h"
#include "pi_common/motor_servo.h"
#include "pi_common/sys_utils.h"
#include "pi_common/udp_transport.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <iomanip>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace pi_model_control
{

std::array<double, 12> robotToZjtOrder(const std::vector<double>& rbt)
{
    if (rbt.size() < 12) throw std::invalid_argument("robotToZjtOrder expects at least 12 joints");
    std::array<double, 12> zjt{};
    for (int i = 0; i < 6; ++i)
    {
        zjt[static_cast<size_t>(i)] = rbt[static_cast<size_t>(6 + i)];     // Right leg
        zjt[static_cast<size_t>(6 + i)] = rbt[static_cast<size_t>(i)];     // Left leg
    }
    return zjt;
}

std::vector<double> zjtToRobotOrder(const std::array<double, 12>& zjt)
{
    std::vector<double> rbt(12, 0.0);
    for (int i = 0; i < 6; ++i)
    {
        rbt[static_cast<size_t>(i)] = zjt[static_cast<size_t>(6 + i)];     // Left leg
        rbt[static_cast<size_t>(6 + i)] = zjt[static_cast<size_t>(i)];     // Right leg
    }
    return rbt;
}

const char* zjtModeToString(int mode)
{
    switch (mode)
    {
        case zjt_pi::rs_free:   return "FREE";
        case zjt_pi::rs_wait:   return "WAIT";
        case zjt_pi::rs_reset:  return "RESET";
        case zjt_pi::rs_stand:  return "STAND";
        case zjt_pi::rs_walk:   return "WALK";
        case zjt_pi::rs_stop:   return "STOP";
        case zjt_pi::rs_test:   return "SIN";
        case zjt_pi::rs_iktest: return "IK";
        default:                return "UNKNOWN";
    }
}

namespace
{

constexpr int kJoyBtnA = 0;
constexpr int kJoyBtnX = 2;
constexpr int kJoyBtnBack = 6;
constexpr int kJoyBtnStart = 7;

ModelControlConfig loadEffectiveConfig(const Options& opts)
{
    ModelControlConfig cfg = ModelControlConfig::loadFromFile(opts.configFile);
    if (opts.hasDryRunOverride) cfg.dryRun = opts.dryRunOverride;
    if (opts.lockDryRun)        { cfg.allowRealOutput = false; cfg.dryRun = true; }
    if (opts.noKeyboard)        cfg.enableKeyboard = false;
    if (opts.noJoystick)        cfg.enableJoystick = false;
    if (!opts.joyDeviceOverride.empty()) cfg.joyDevice = opts.joyDeviceOverride;
    return cfg;
}

class ModelControllerApp
{
public:
    explicit ModelControllerApp(const Options& opts)
        : configFile_(opts.configFile),
          cfg_(loadEffectiveConfig(opts))
    {
        outputEnabled_ = (!cfg_.dryRun && cfg_.allowRealOutput);
        armedWaitReset_ = outputEnabled_;
        desired_.command = zjt_pi::rs_wait;
        targetPosRbt_.assign(12, 0.0);
        targetVelRbt_.assign(12, 0.0);
        targetTauRbt_.assign(12, 0.0);
    }

    ~ModelControllerApp() { stop(); }

    int checkController()
    {
        const double dt = 1.0 / cfg_.controlFreq;
        zjt_pi::ZjtPiRuntime runtime(dt, cfg_.urdfPath);
        runtime.setRecordCsv(false);

        const std::array<double, 12> qHome = {
            -0.5, 0.2, 0.0, 1.0, -0.5, -0.2,
            -0.5, 0.2, 0.0, 1.0, -0.5,  0.0};
        const std::array<double, 12> zeros{};

        const std::array<int, 6> modes = {
            zjt_pi::rs_wait,
            zjt_pi::rs_reset,
            zjt_pi::rs_walk,
            zjt_pi::rs_stand,
            zjt_pi::rs_iktest,
            zjt_pi::rs_test};

        for (int mode : modes)
        {
            zjt_pi::UserInterface ui{};
            ui.command = mode;
            if (mode == zjt_pi::rs_walk) ui.desired_vx = 0.1;
            const int steps = (mode == zjt_pi::rs_stand) ? static_cast<int>(cfg_.controlFreq * 1.8) : 10;
            for (int k = 0; k < steps; ++k)
            {
                runtime.setSensor(qHome, zeros, zeros, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 9.81);
                runtime.setDesired(ui);
                runtime.step();
                for (int j = 0; j < 12; ++j)
                {
                    const size_t idx = static_cast<size_t>(j);
                    if (!std::isfinite(runtime.targetPos()[idx]) ||
                        !std::isfinite(runtime.targetVel()[idx]) ||
                        !std::isfinite(runtime.targetTau()[idx]) ||
                        !std::isfinite(runtime.mit().feedforward[idx]) ||
                        !std::isfinite(runtime.mit().kp[idx]) ||
                        !std::isfinite(runtime.mit().kd[idx]))
                    {
                        std::fprintf(stderr, "CheckController FAILED: non-finite output in mode %s at step %d\n",
                                     zjtModeToString(mode), k);
                        return 1;
                    }
                }
            }
            std::printf("Mode %-5s OK | tau[0..5] (R):", zjtModeToString(mode));
            for (int j = 0; j < 6; ++j) std::printf(" %+.2f", runtime.targetTau()[static_cast<size_t>(j)]);
            std::printf("\n");
        }
        std::printf("ModelControl check OK: URDF=%s, dt=%.4f s (%.1f Hz)\n",
                    cfg_.urdfPath.c_str(), dt, cfg_.controlFreq);
        return 0;
    }

    int checkReadOnly()
    {
        if (!startHardware(false)) return 1;
        const double tiltDeg = pi_common::tiltFromProjectedGravityZ(imu_.projGz) * (180.0 / M_PI);
        std::printf("Read-only hardware check OK: %zu motors + IMU online "
                    "(roll=%.2f pitch=%.2f yaw=%.2f deg, az=%.2f m/s^2, tilt=%.2f deg). Zero torque sent.\n",
                    motorServo_.motorCount(),
                    imu_.rollRad * 180.0 / M_PI, imu_.pitchRad * 180.0 / M_PI, imu_.yawRad * 180.0 / M_PI,
                    imu_.azMS2, tiltDeg);
        return 0;
    }

    int run()
    {
        std::string rtNote;
        if (!pi_common::lockProcessMemory(&rtNote))
            log_.line() << "[WARN] " << rtNote << '\n';
        if (!pi_common::setCurrentThreadRealtime(60, "pi_mc_ctrl", &rtNote))
            log_.line() << "[WARN] " << rtNote << '\n';

        monitorPub_.init(cfg_.monitorHost, cfg_.monitorPort);
        baseStatusPub_.init("127.0.0.1", cfg_.busCtrlPort);
        if (!cmdRx_.bind(cfg_.cmdPort, "127.0.0.1"))
            log_.line() << "[WARN] Failed to bind UDP command port " << cfg_.cmdPort << '\n';

        if (cfg_.enableJoystick && !cfg_.joyDevice.empty())
            joystick_.start(cfg_.joyDevice);

        if (!startHardware(true)) return 1;

        const double dt = 1.0 / cfg_.controlFreq;
        runtime_ = std::make_unique<zjt_pi::ZjtPiRuntime>(dt, cfg_.urdfPath);
        runtime_->setRecordCsv(cfg_.recordCsv, cfg_.csvLogDir);

        if (cfg_.enableKeyboard)
            keyboard_ = std::make_unique<pi_common::KeyboardInput>();

        if (outputEnabled_)
            motorServo_.enterDamping(0.0);

        log_.line() << "ModelControl ready (" << (outputEnabled_ ? "REAL/ARMED" : "DRY RUN")
                    << ", " << cfg_.controlFreq << " Hz, PD=" << cfg_.pdCtrlFreq << " Hz).\n"
                    << "Keys: 9=Enable, 0=DryRun, p=Reset, w=Walk, t=Stand(WBC), i=IK, s=Sin, "
                    << "u/j/h/k/y/o/x=Vel, Space=Stop.\n";

        auto cycle = pi_common::LoopScheduler<>::fromHz(cfg_.controlFreq);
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
            pollKeyboard();
            pollJoystick();
            pollUdpCommand();
            if (shouldStop()) break;

            stepController();
            publishOutputs();
            maybeLogTiming(loopSec);
            cycle.sleep();
        }

        monitorPub_.publishEnable(false, "STOPPED", 0, 0, 0);
        return 0;
    }

private:
    bool shouldStop() const { return quit_ || pi_common::stopRequested(); }

    std::string stateLabel() const
    {
        if (!outputEnabled_) return std::string("DRYRUN_") + zjtModeToString(desired_.command);
        if (armedWaitReset_) return "ARMED_WAIT_RESET";
        return std::string("ACTIVE_") + zjtModeToString(desired_.command);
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

        pi_common::MotorServoConfig scfg;
        scfg.robotParamFile = cfg_.robotParamPath;
        scfg.busCtrlPort = cfg_.busCtrlPort;
        scfg.jointMap = {cfg_.numActions, cfg_.mapIndex, cfg_.motorDirection};
        scfg.kp = cfg_.lowLevelKp;
        scfg.kd = cfg_.lowLevelKd;
        scfg.initialTargetRbtPos.assign(static_cast<size_t>(cfg_.numActions), 0.0);
        scfg.pdCtrlFreq = cfg_.pdCtrlFreq;
        scfg.startupTimeout = cfg_.startupTimeout;
        scfg.protectKd = cfg_.protectKd;
        scfg.maxTiltRad = cfg_.maxTiltRad;
        scfg.tiltProtectEnable = withProtection && cfg_.tiltProtectEnable;
        scfg.faultProtectEnable = withProtection && cfg_.faultProtectEnable;
        scfg.torqueLimit = cfg_.torqueLimit;
        scfg.lowLevelPdEnable = cfg_.lowLevelPdEnable;
        if (withProtection)
        {
            scfg.jointPosLower = cfg_.jointPosLower;
            scfg.jointPosUpper = cfg_.jointPosUpper;
            scfg.protectionKd = cfg_.protectionKd;
            scfg.protectionDuration = cfg_.protectionDuration;
        }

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
            if (!std::isfinite(joint_.q[idx]) || !std::isfinite(joint_.dq[idx]) || !std::isfinite(joint_.tau[idx]))
                sensorsFresh_ = false;
        }

        if (motorServo_.consumeSafetyTripped())
        {
            log_.line() << "[ERROR] Safety protection tripped (" << motorServo_.lastSafetyTripReason()
                        << "); disarming to DRY RUN.\n";
            disarm(false);
        }
        if (!sensorsFresh_ && outputEnabled_)
        {
            log_.line() << "[ERROR] Sensor stale during real output; disarming to DRY RUN.\n";
            disarm(true);
        }
    }

    void disarm(bool damp)
    {
        const bool wasActive = motorServo_.isActive();
        outputEnabled_ = false;
        armedWaitReset_ = false;
        if (damp && wasActive) motorServo_.enterDamping(cfg_.dampingDuration);
        else                   motorServo_.relax();
        log_.line() << "[INFO] Output DISABLED (DRY RUN, mode=" << zjtModeToString(desired_.command) << ").\n";
    }

    void enableReal()
    {
        if (!cfg_.allowRealOutput)
        {
            log_.line() << "[WARN] Real output is locked off (--lock-dry-run / allow_real_output=false).\n";
            return;
        }
        if (outputEnabled_) return;
        if (!isJoystickCentered())
        {
            log_.line() << "[WARN] Center joystick sticks before 9/Start handover.\n";
            return;
        }
        if (!sensorsFresh_)
        {
            log_.line() << "[ERROR] Sensors not fresh; handover rejected.\n";
            return;
        }
        motorServo_.clearSafetyTripped();
        motorServo_.enterDamping(0.0);
        desired_.command = zjt_pi::rs_wait;
        desired_.desired_vx = desired_.desired_vy = desired_.desired_wz = desired_.desired_yaw = 0.0;
        outputEnabled_ = true;
        armedWaitReset_ = true;
        log_.line() << "[WARN] Output ENABLED (ARMED/WAIT). Damping hold; press p/X to reset.\n";
    }

    void requestMode(int newMode)
    {
        if (newMode == zjt_pi::rs_reset)
        {
            if (outputEnabled_ && !sensorsFresh_)
            {
                log_.line() << "[ERROR] Sensors not fresh; reset rejected.\n";
                return;
            }
            desired_.command = zjt_pi::rs_reset;
            armedWaitReset_ = false;
            log_.line() << "[INFO] Mode -> RESET (" << (outputEnabled_ ? "REAL" : "DRY") << ").\n";
            return;
        }

        if (outputEnabled_ && armedWaitReset_ && newMode != zjt_pi::rs_wait)
        {
            log_.line() << "[WARN] Armed WAIT requires p/X reset before switching to "
                        << zjtModeToString(newMode) << ".\n";
            return;
        }

        desired_.command = newMode;
        log_.line() << "[INFO] Mode -> " << zjtModeToString(newMode)
                    << " (" << (outputEnabled_ ? "REAL" : "DRY") << ").\n";
    }

    void setVelocity(double vx, double vy, double yawRate)
    {
        if (!std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(yawRate)) return;
        desired_.desired_vx = std::clamp(vx, cfg_.cmdVelXMin, cfg_.cmdVelXMax);
        desired_.desired_vy = std::clamp(vy, cfg_.cmdVelYMin, cfg_.cmdVelYMax);
        desired_.desired_wz = std::clamp(yawRate, cfg_.cmdVelYawMin, cfg_.cmdVelYawMax);
        // ZJT walk reads ndesired_yaw as yaw-rate reference.
        desired_.desired_yaw = desired_.desired_wz;
    }

    bool isJoystickCentered() const
    {
        hightorque_hw::JoystickState joy;
        if (!joystick_.getState(joy)) return true;
        auto busy = [&](int idx) {
            return idx < static_cast<int>(joy.axes.size()) &&
                   std::abs(joy.axes[static_cast<size_t>(idx)]) >= 0.12;
        };
        return !busy(0) && !busy(1) && !busy(3) && !busy(4);
    }

    void pollKeyboard()
    {
        if (!keyboard_) return;
        const char key = keyboard_->readKey();
        if (key == 0) return;

        switch (key)
        {
            case ' ':
                if (motorServo_.isActive()) motorServo_.enterDamping(0.0);
                quit_ = true;
                break;
            case '9': enableReal(); break;
            case '0': disarm(true); break;
            case 'p': case 'P': requestMode(zjt_pi::rs_reset); break;
            case 'w': case 'W': requestMode(zjt_pi::rs_walk); break;
            case 't': case 'T': requestMode(zjt_pi::rs_stand); break;
            case 'i': case 'I': requestMode(zjt_pi::rs_iktest); break;
            case 's': case 'S': requestMode(zjt_pi::rs_test); break;
            case 'u': case 'U': setVelocity(desired_.desired_vx + 0.05, desired_.desired_vy, desired_.desired_yaw); break;
            case 'j': case 'J': setVelocity(desired_.desired_vx - 0.05, desired_.desired_vy, desired_.desired_yaw); break;
            case 'h': case 'H': setVelocity(desired_.desired_vx, desired_.desired_vy + 0.05, desired_.desired_yaw); break;
            case 'k': case 'K': setVelocity(desired_.desired_vx, desired_.desired_vy - 0.05, desired_.desired_yaw); break;
            case 'y': case 'Y': setVelocity(desired_.desired_vx, desired_.desired_vy, desired_.desired_yaw + 0.10); break;
            case 'o': case 'O': setVelocity(desired_.desired_vx, desired_.desired_vy, desired_.desired_yaw - 0.10); break;
            case 'x': case 'X': setVelocity(0.0, 0.0, 0.0); break;
            default: break;
        }
    }

    void pollJoystick()
    {
        hightorque_hw::JoystickState joy;
        if (!joystick_.getState(joy))
        {
            if (joyConnected_)
            {
                joyConnected_ = false;
                prevStart_ = prevX_ = prevA_ = false;
                setVelocity(0.0, 0.0, 0.0);
            }
            return;
        }
        joyConnected_ = true;

        auto btn = [&](int idx) {
            return idx < static_cast<int>(joy.buttons.size()) && joy.buttons[static_cast<size_t>(idx)] == 1;
        };
        if (btn(kJoyBtnBack))
        {
            if (motorServo_.isActive()) motorServo_.enterDamping(0.0);
            quit_ = true;
            return;
        }

        const bool s = btn(kJoyBtnStart), x = btn(kJoyBtnX), a = btn(kJoyBtnA);
        const bool sRise = s && !prevStart_, xRise = x && !prevX_, aRise = a && !prevA_;
        prevStart_ = s; prevX_ = x; prevA_ = a;

        const double now = pi_common::monotonicNowSec();
        if (now - lastJoyBtnSec_ > 0.4)
        {
            if (sRise) { lastJoyBtnSec_ = now; enableReal(); return; }
            if (xRise) { lastJoyBtnSec_ = now; requestMode(zjt_pi::rs_reset); return; }
            if (aRise)
            {
                lastJoyBtnSec_ = now;
                requestMode(desired_.command == zjt_pi::rs_walk ? zjt_pi::rs_stand : zjt_pi::rs_walk);
                return;
            }
        }

        auto axis = [&](int idx) {
            if (idx >= static_cast<int>(joy.axes.size())) return 0.0;
            const double v = joy.axes[static_cast<size_t>(idx)];
            if (std::abs(v) < 0.05) return 0.0;
            return (v > 0.0 ? (v - 0.05) : (v + 0.05)) / 0.95;
        };
        const double ax1 = axis(1), ax0 = axis(0), ax4 = axis(4), ax3 = axis(3);
        constexpr double kScale = 0.10;
        constexpr double kvScale = 0.40;
        desired_.desired_lfoot_x = ax1 * kScale;
        desired_.desired_lfoot_y = ax0 * 0.5 * kScale;
        desired_.desired_rfoot_x = ax4 * kScale;
        desired_.desired_rfoot_y = ax3 * 0.5 * kScale;
        desired_.desired_pitch = ax4 * 0.3 * kvScale;
        setVelocity(ax1 * kvScale, ax0 * 0.5 * kvScale, ax3 * 0.3 * kvScale);
    }

    void pollUdpCommand()
    {
        char buf[256];
        const ssize_t n = cmdRx_.recvFrom(buf, sizeof(buf) - 1, 0);
        if (n <= 0) return;
        buf[n] = '\0';

        std::istringstream iss(buf);
        std::string cmd;
        if (!(iss >> cmd)) return;

        if (cmd == "enable" || cmd == "9")      enableReal();
        else if (cmd == "disable" || cmd == "0") disarm(true);
        else if (cmd == "reset" || cmd == "p")  requestMode(zjt_pi::rs_reset);
        else if (cmd == "wait")                 requestMode(zjt_pi::rs_wait);
        else if (cmd == "walk" || cmd == "w")   requestMode(zjt_pi::rs_walk);
        else if (cmd == "stand" || cmd == "t")  requestMode(zjt_pi::rs_stand);
        else if (cmd == "ik" || cmd == "i")     requestMode(zjt_pi::rs_iktest);
        else if (cmd == "sin" || cmd == "s")    requestMode(zjt_pi::rs_test);
        else if (cmd == "stop")
        {
            if (motorServo_.isActive()) motorServo_.enterDamping(0.0);
            quit_ = true;
        }
        else if (cmd == "vel")
        {
            double vx = 0.0, vy = 0.0, dyaw = 0.0;
            if (iss >> vx >> vy >> dyaw) setVelocity(vx, vy, dyaw);
        }
    }

    void stepController()
    {
        if (!runtime_ || !joint_.received || !imu_.received) return;

        const auto qZjt = robotToZjtOrder(joint_.q);
        const auto dqZjt = robotToZjtOrder(joint_.dq);
        const auto tauZjt = robotToZjtOrder(joint_.tau);

        runtime_->setSensor(qZjt, dqZjt, tauZjt,
                            imu_.rollRad, imu_.pitchRad, imu_.yawRad,
                            imu_.gxRadS, imu_.gyRadS, imu_.gzRadS,
                            imu_.axMS2, imu_.ayMS2, imu_.azMS2);
        runtime_->setDesired(desired_);
        runtime_->step();

        targetPosRbt_ = zjtToRobotOrder(runtime_->targetPos());
        targetVelRbt_ = zjtToRobotOrder(runtime_->targetVel());
        targetTauRbt_ = zjtToRobotOrder(runtime_->targetTau());

        bool finiteOk = true;
        for (size_t i = 0; i < 12; ++i)
        {
            if (!std::isfinite(targetPosRbt_[i]) ||
                !std::isfinite(targetVelRbt_[i]) ||
                !std::isfinite(targetTauRbt_[i]))
            {
                finiteOk = false;
                break;
            }
        }
        if (!finiteOk)
        {
            log_.line() << "[ERROR] Non-finite controller output; disarming.\n";
            if (outputEnabled_) disarm(true);
            return;
        }

        if (outputEnabled_ && !armedWaitReset_)
        {
            if (cfg_.mitJointPd)
            {
                const auto &cmd = runtime_->mit();
                const auto kp = zjtToRobotOrder(cmd.kp);
                const auto kd = zjtToRobotOrder(cmd.kd);
                const auto ff = zjtToRobotOrder(cmd.feedforward);
                if (!motorServo_.setMitTarget(targetPosRbt_.data(), targetVelRbt_.data(),
                                              ff.data(), cfg_.numActions, kp.data(), kd.data()))
                    disarm(true);
            }
            else if (!motorServo_.setMitTarget(targetPosRbt_, targetVelRbt_, targetTauRbt_))
                disarm(true);
        }
    }

    void publishOutputs()
    {
        const double now = pi_common::monotonicNowSec();
        if ((now - lastMonSec_) >= 0.02)
        {
            lastMonSec_ = now;
            const std::string st = stateLabel();
            if (joint_.received) monitorPub_.publishState(joint_.q, joint_.dq, joint_.tau);
            monitorPub_.publishEnable(outputEnabled_ && !armedWaitReset_, st,
                                      desired_.desired_vx, desired_.desired_vy, desired_.desired_yaw);
            monitorPub_.publishTarget(targetPosRbt_, st, !(outputEnabled_ && !armedWaitReset_),
                                      targetVelRbt_, targetTauRbt_);
            hightorque_hw::JoystickState joy;
            if (joyConnected_ && joystick_.getState(joy)) monitorPub_.publishJoy(joy.axes);
        }

        if (!joint_.motorOnline.empty() && (now - lastOledPushSec_) >= 0.2)
        {
            lastOledPushSec_ = now;
            std::string msg = "motors ";
            msg.reserve(7 + joint_.motorOnline.size());
            for (uint8_t on : joint_.motorOnline) msg.push_back(on ? '1' : '0');
            baseStatusPub_.sendText(msg);
        }
    }

    void maybeLogTiming(double nowSec)
    {
        if ((nowSec - lastRtLogSec_) < 5.0) return;
        lastRtLogSec_ = nowSec;
        const auto pd = motorServo_.consumeTimingStats();
        const double ctrlAvg = ctrlTicks_ ? (ctrlPeriodSumMs_ / static_cast<double>(ctrlTicks_)) : 0.0;
        const double pdAvg = pd.ticks ? (pd.sumPeriodMs / static_cast<double>(pd.ticks)) : 0.0;
        log_.line() << "[RT] state=" << stateLabel()
                    << " | ctrl=" << std::fixed << std::setprecision(2) << ctrlAvg
                    << "ms(max " << ctrlPeriodMaxMs_ << ") | pd=" << pdAvg
                    << "ms(max " << pd.maxPeriodMs << ", overruns=" << pd.overruns << ")\n";
        ctrlTicks_ = 0; ctrlPeriodSumMs_ = 0.0; ctrlPeriodMaxMs_ = 0.0;
    }

    void stop()
    {
        keyboard_.reset();
        joystick_.stop();
        cmdRx_.close();
        motorServo_.stopControlAndDamp();
        imuFeed_.stop();
        motorServo_.shutdownBus();
        runtime_.reset();
    }

    std::string configFile_;
    ModelControlConfig cfg_;
    std::unique_ptr<zjt_pi::ZjtPiRuntime> runtime_;
    zjt_pi::UserInterface desired_{};
    std::vector<double> targetPosRbt_, targetVelRbt_, targetTauRbt_;

    bool outputEnabled_{false};
    bool armedWaitReset_{false};
    bool sensorsFresh_{false};
    bool quit_{false};
    bool joyConnected_{false};
    bool prevStart_{false}, prevX_{false}, prevA_{false};
    double lastJoyBtnSec_{0.0}, lastMonSec_{0.0}, lastOledPushSec_{0.0}, lastRtLogSec_{0.0};

    uint64_t ctrlTicks_{0};
    double ctrlPeriodSumMs_{0.0}, ctrlPeriodMaxMs_{0.0};

    pi_common::JointStateSnapshot joint_;
    pi_common::ImuSnapshot imu_;
    pi_common::AsyncLog log_;
    pi_common::MonitorPublisher monitorPub_;
    pi_common::UdpSender baseStatusPub_;
    pi_common::UdpReceiver cmdRx_;
    pi_common::ImuFeed imuFeed_;
    pi_common::MotorServo motorServo_;
    std::unique_ptr<pi_common::KeyboardInput> keyboard_;
    hightorque_hw::JoystickInput joystick_;
};

} // namespace

int runController(const Options& options)
{
    pi_common::installSignalHandlers();
    if (options.mode == Mode::CheckJoystick)
    {
        const std::string dev = options.joyDeviceOverride.empty()
                                    ? ModelControlConfig::loadFromFile(options.configFile).joyDevice
                                    : options.joyDeviceOverride;
        return pi_common::runJoystickCheck(dev, pi_common::g_stopRequested);
    }

    ModelControllerApp app(options);
    if (options.mode == Mode::CheckController) return app.checkController();
    if (options.mode == Mode::ReadOnly)        return app.checkReadOnly();
    return app.run();
}

} // namespace pi_model_control
