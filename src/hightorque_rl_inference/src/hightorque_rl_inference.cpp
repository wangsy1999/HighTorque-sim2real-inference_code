/**
 * @file hightorque_rl_inference.cpp
 * @brief Pure C++ (zero-ROS) HighTorque RL Inference runtime for Mini Pi 12-DoF.
 *
 * Uses:
 * - PolicyCore (pure C++17 + Eigen3 + yaml-cpp) for state machine, obs & action math
 * - Native POSIX MotorRobot driver (replaces ROS livelybot_serial)
 * - Native YesenseImuDriver or loopback UDP IMU feed from hightorque_robot_base
 * - Native Linux JoystickInput (/dev/input/js0) and KeyboardInput (termios)
 * - Loopback UDP JSON telemetry for monitor/joint_monitor.py
 * - RKNN NPU runtime on ARM64 (RK3588)
 */

#include "hightorque_rl_inference/hightorque_rl_inference.h"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <sstream>

namespace hightorque_rl_inference
{

namespace
{

unsigned char* readFileData(const char* filename, int* modelSize)
{
    FILE* fp = std::fopen(filename, "rb");
    if (!fp)
    {
        std::fprintf(stderr, "[ERROR] Failed to open policy file: %s\n", filename);
        return nullptr;
    }
    std::fseek(fp, 0, SEEK_END);
    const long size = std::ftell(fp);
    if (size <= 0)
    {
        std::fclose(fp);
        return nullptr;
    }
    std::fseek(fp, 0, SEEK_SET);
    auto* data = static_cast<unsigned char*>(std::malloc(static_cast<size_t>(size)));
    if (!data)
    {
        std::fclose(fp);
        return nullptr;
    }
    const size_t readSize = std::fread(data, 1, static_cast<size_t>(size), fp);
    std::fclose(fp);
    if (readSize != static_cast<size_t>(size))
    {
        std::fprintf(stderr, "[WARN] Policy fread size mismatch: %zu vs %ld\n", readSize, size);
    }
    *modelSize = static_cast<int>(size);
    return data;
}

} // namespace

double HighTorqueRLInference::monotonicNowSec()
{
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}

HighTorqueRLInference::HighTorqueRLInference(const RuntimeOptions& opts)
    : opts_(opts), core_(PolicyConfig{})
{
    std::printf("[INFO] Loading configuration from: %s\n", opts_.configFile.c_str());

    std::string yamlErr;
    PolicyConfig cfg = PolicyConfig::loadFromYaml(opts_.configFile, &yamlErr);
    if (!yamlErr.empty())
    {
        std::fprintf(stderr, "[WARN] YAML parsing issue (%s); using built-in Mini Pi defaults.\n",
                     yamlErr.c_str());
    }

    if (opts_.hasDryRunOverride)     cfg.dryRun = opts_.dryRunOverride;
    if (opts_.hasAllowRealOverride)  cfg.allowRealOutput = opts_.allowRealOverride;
    if (opts_.hasAutoDryRunOverride) cfg.autoDryRun = opts_.autoDryRunOverride;
    if (opts_.hasKeyboardOverride)   cfg.enableKeyboard = opts_.keyboardOverride;
    if (opts_.resetDurationOverride > 1e-3) cfg.resetDuration = opts_.resetDurationOverride;

    if (!cfg.allowRealOutput)
    {
        cfg.dryRun = true;
    }
    cfg.normalize();
    core_.reconfigure(cfg);

    outputEnabled_ = (!cfg.dryRun) && cfg.allowRealOutput;

    if (!cfg.policyName.empty() && cfg.policyName[0] == '/')
    {
        policyPath_ = cfg.policyName;
    }
    else
    {
        policyPath_ = opts_.policyDir + "/" + cfg.policyName;
    }

    std::printf("[INFO] Inference configuration summary (0-ROS native C++):\n");
    std::printf("  num_actions: %d, num_single_obs: %d, frame_stack: %d (total obs: %d, history_order=%s, backfill=%s, gait_phase=%s)\n",
                cfg.numActions, cfg.numSingleObs, cfg.frameStack, cfg.totalObsDim(),
                cfg.historyOrder.c_str(), cfg.historyBackfill ? "true" : "false",
                cfg.useGaitPhase ? "true" : "false");
    std::printf("  rl_ctrl_freq: %.1f Hz, pd_ctrl_freq: %.1f Hz, cycle_time: %.3f s, reset_duration: %.2f s\n",
                cfg.rlCtrlFreq, cfg.pdCtrlFreq, cfg.cycleTime, cfg.resetDuration);
    std::printf("  obs_scales: cmd_lin=%.2f, cmd_ang=%.2f, dof_pos=%.2f, dof_vel=%.3f, ang_vel=%.2f\n",
                cfg.cmdLinVelScale, cfg.cmdAngVelScale, cfg.rbtLinPosScale, cfg.rbtLinVelScale, cfg.rbtAngVelScale);
    std::printf("  action_scale: %.3f (standby: %.3f)\n", cfg.actionScale, cfg.standbyActionScale);
    std::printf("  cmd_vel limits: x=[%.2f, %.2f], y=[%.2f, %.2f], yaw=[%.2f, %.2f]\n",
                cfg.cmdVelXMin, cfg.cmdVelXMax, cfg.cmdVelYMin, cfg.cmdVelYMax, cfg.cmdVelYawMin, cfg.cmdVelYawMax);
    std::printf("  startup_mode: %s (allow_real_output=%s, auto_dry_run=%s)\n",
                outputEnabled_ ? "REAL_OUTPUT" : "DRY_RUN (output OFF)",
                cfg.allowRealOutput ? "true" : "false",
                cfg.autoDryRun ? "true" : "false");
    std::printf("  safety: max_reset_speed=%.2f rad/s, tilt_protect=%s(%.2f rad), protect_kd=%.2f\n",
                cfg.maxResetSpeed, cfg.tiltProtectEnable ? "ON" : "OFF", cfg.maxTiltRad, cfg.protectKd);
    std::printf("  hardware_yaml: %s\n", opts_.robotParamFile.c_str());
    std::printf("  policy_path: %s\n", policyPath_.c_str());
    std::printf("  udp: monitor=%s:%u, cmd=%u, imu_in=%u, bus_ctrl=%u\n",
                opts_.monitorHost.c_str(), opts_.monitorPort, opts_.cmdPort, opts_.imuUdpPort, opts_.busCtrlPort);
    std::fflush(stdout);

    robotJointPositions_ = Eigen::VectorXd::Zero(cfg.numActions);
    robotJointVelocities_ = Eigen::VectorXd::Zero(cfg.numActions);
    robotJointEfforts_ = Eigen::VectorXd::Zero(cfg.numActions);
    directTargetRbtPos_ = Eigen::VectorXd::Map(cfg.defaultDofPos.data(), cfg.numActions);
}

HighTorqueRLInference::~HighTorqueRLInference()
{
    stop();
    releasePolicy();
}

void HighTorqueRLInference::releasePolicy()
{
#ifdef PLATFORM_ARM
    if (rknnInitialized_)
    {
        rknn_destroy(ctx_);
        rknnInitialized_ = false;
    }
#endif
}

void HighTorqueRLInference::stopControlAndDamp()
{
    if (controlStopped_.exchange(true))
    {
        return;
    }
    const DirectMotorMode prevMode = directMotorMode_.load();
    const bool wasEnergized = (prevMode == DIRECT_ACTIVE || prevMode == DIRECT_DAMPING);

    quit_.store(true);
    if (pdThread_.joinable())
    {
        pdThread_.join();
    }

    if (rb_ && wasEnergized)
    {
        std::printf("[shutdown] Applying 200 ms protective damping (kp=0, kd=%.2f)...\n",
                    core_.config().protectKd);
        for (int i = 0; i < 40; ++i)
        {
            sendProtectDamping();
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    }

    if (rb_)
    {
        for (size_t i = 0; i < rb_->motorCount(); ++i)
        {
            rb_->motor(i)->setPosVelTqeKpKd(0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        }
        rb_->sendMotorCommands();
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    directMotorMode_.store(DIRECT_RELAXED);
    outputEnabled_ = false;
    core_.resetToNotReady();
    releasePolicy();
}

void HighTorqueRLInference::stopMotors()
{
    if (motorsStopped_.exchange(true))
    {
        return;
    }

    joystick_.stop();
    imuUdpRunning_.store(false);
    if (imuUdpThread_.joinable())
    {
        imuUdpThread_.join();
    }
    imuUdp_.close();
    serialImu_.stop();
    cmdUdp_.close();

    if (rb_)
    {
        std::printf("[shutdown] Stopping and closing native motor driver...\n");
        rb_->shutdown();
        rb_.reset();
    }

    if (acquiredBusFromBase_)
    {
        std::string reply;
        udpRequestReply(opts_.busCtrlPort, "release", reply, 500);
        acquiredBusFromBase_ = false;
    }
}

void HighTorqueRLInference::stop()
{
    stopControlAndDamp();
    stopMotors();
}

void HighTorqueRLInference::sendProtectDamping()
{
    if (!rb_)
    {
        return;
    }
    const float kd = static_cast<float>(core_.config().protectKd);
    for (size_t i = 0; i < rb_->motorCount(); ++i)
    {
        rb_->motor(i)->setPosVelTqeKpKd(0.0f, 0.0f, 0.0f, 0.0f, kd);
    }
    rb_->sendMotorCommands();
}

void HighTorqueRLInference::setDirectMotorTarget(const std::vector<double>& rbtTargets)
{
    const auto& cfg = core_.config();
    if (!outputEnabled_ || !cfg.allowRealOutput)
    {
        return;
    }
    for (double q : rbtTargets)
    {
        if (!std::isfinite(q))
        {
            std::fprintf(stderr, "[ERROR] Refusing non-finite motor target; disarming real output!\n");
            disableRealOutput();
            return;
        }
    }
    {
        std::lock_guard<std::mutex> tlk(targetMutex_);
        for (int i = 0; i < cfg.numActions && i < static_cast<int>(rbtTargets.size()); ++i)
        {
            directTargetRbtPos_[i] = rbtTargets[static_cast<size_t>(i)];
        }
    }
    directMotorMode_.store(DIRECT_ACTIVE);
}

void HighTorqueRLInference::publishDirectRobotState()
{
    const auto& cfg = core_.config();
    if (!cfg.publishRbtState)
    {
        return;
    }
    std::vector<double> q(static_cast<size_t>(cfg.numActions), 0.0);
    std::vector<double> dq(static_cast<size_t>(cfg.numActions), 0.0);
    std::vector<double> tau(static_cast<size_t>(cfg.numActions), 0.0);
    {
        std::shared_lock<std::shared_timed_mutex> lk(mutex_);
        for (int i = 0; i < cfg.numActions; ++i)
        {
            const size_t idx = static_cast<size_t>(i);
            q[idx] = robotJointPositions_[i];
            dq[idx] = robotJointVelocities_[i];
            tau[idx] = robotJointEfforts_[i];
        }
    }
    monitorPub_.publishState(q, dq, tau);
}

void HighTorqueRLInference::onImuSample(const hightorque_hw::ImuSample& sample, bool relayToMonitor)
{
    if (!sample.valid ||
        !std::isfinite(sample.qw) || !std::isfinite(sample.qx) ||
        !std::isfinite(sample.qy) || !std::isfinite(sample.qz) ||
        !std::isfinite(sample.gxRadS) || !std::isfinite(sample.gyRadS) || !std::isfinite(sample.gzRadS))
    {
        return;
    }

    {
        std::unique_lock<std::shared_timed_mutex> lk(mutex_);
        quat_ = Eigen::Quaterniond(sample.qw, sample.qx, sample.qy, sample.qz);
        if (quat_.squaredNorm() > 1e-12)
        {
            projectedGravity_ = quat_.normalized().conjugate() * Eigen::Vector3d(0.0, 0.0, -1.0);
        }
        else
        {
            projectedGravity_ = Eigen::Vector3d(0.0, 0.0, -1.0);
        }
        baseAngVel_ << sample.gxRadS, sample.gyRadS, sample.gzRadS;
        lastImuSec_ = monotonicNowSec();
        imuReceived_ = true;
    }

    if (relayToMonitor)
    {
        monitorPub_.publishImu(sample);
    }
}

void HighTorqueRLInference::imuUdpLoop()
{
    ImuUdpPacket pkt{};
    while (imuUdpRunning_.load() && !quit_.load())
    {
        ssize_t n = imuUdp_.recvFrom(&pkt, sizeof(pkt), 20);
        if (n == static_cast<ssize_t>(sizeof(pkt)) && pkt.magic == 0x494D5531)
        {
            hightorque_hw::ImuSample s;
            s.timestampSec = pkt.timestampSec;
            s.qw = pkt.qw;
            s.qx = pkt.qx;
            s.qy = pkt.qy;
            s.qz = pkt.qz;
            s.rollRad = pkt.rollRad;
            s.pitchRad = pkt.pitchRad;
            s.yawRad = pkt.yawRad;
            s.gxRadS = pkt.gxRadS;
            s.gyRadS = pkt.gyRadS;
            s.gzRadS = pkt.gzRadS;
            s.axMS2 = pkt.axMS2;
            s.ayMS2 = pkt.ayMS2;
            s.azMS2 = pkt.azMS2;
            s.valid = true;
            // robot_base already sends IMU JSON to monitor; don't duplicate
            onImuSample(s, false);
        }
    }
}

bool HighTorqueRLInference::initImu()
{
    const bool tryUdp = (opts_.imuSource == "auto" || opts_.imuSource == "udp");
    if (tryUdp)
    {
        if (imuUdp_.bind(opts_.imuUdpPort, "127.0.0.1"))
        {
            imuUdpRunning_.store(true);
            imuUdpThread_ = std::thread(&HighTorqueRLInference::imuUdpLoop, this);
            if (opts_.imuSource == "udp")
            {
                std::printf("[INFO] IMU source: UDP loopback (127.0.0.1:%u)\n", opts_.imuUdpPort);
                return true;
            }
            // Wait up to 400 ms to see if hightorque_robot_base is already streaming IMU over UDP
            for (int i = 0; i < 40 && !quit_.load(); ++i)
            {
                {
                    std::shared_lock<std::shared_timed_mutex> lk(mutex_);
                    if (imuReceived_)
                    {
                        std::printf("[INFO] IMU source: UDP loopback from robot_base (127.0.0.1:%u)\n",
                                    opts_.imuUdpPort);
                        return true;
                    }
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
            // No UDP feed detected; stop UDP listener and open /dev/ttyS7 directly
            imuUdpRunning_.store(false);
            if (imuUdpThread_.joinable())
            {
                imuUdpThread_.join();
            }
            imuUdp_.close();
        }
    }

    std::string imuErr;
    if (!serialImu_.start(
            opts_.imuPort, opts_.imuBaudrate,
            [this](const hightorque_hw::ImuSample& sample) {
                this->onImuSample(sample, true);
            },
            &imuErr))
    {
        std::fprintf(stderr, "[ERROR] Failed to open Yesense IMU %s: %s\n",
                     opts_.imuPort.c_str(), imuErr.c_str());
        return false;
    }
    ownsSerialImu_ = true;
    std::printf("[INFO] IMU source: direct serial (%s @ %u)\n",
                opts_.imuPort.c_str(), opts_.imuBaudrate);
    return true;
}

bool HighTorqueRLInference::initMotorDriver()
{
    const auto& cfg = core_.config();

    // If hightorque_robot_base is running, ask its read-only state reader to yield /dev/ttyACM*
    std::string reply;
    if (udpRequestReply(opts_.busCtrlPort, "acquire", reply, 2500))
    {
        std::printf("[INFO] Motor serial bus acquired from robot_base (%s)\n", reply.c_str());
        acquiredBusFromBase_ = true;
        std::this_thread::sleep_for(std::chrono::milliseconds(120));
    }

    rb_ = std::make_unique<hightorque_hw::MotorRobot>();
    std::string err;
    if (!rb_->init(opts_.robotParamFile, &quit_, &err))
    {
        std::fprintf(stderr, "[ERROR] Native motor driver init failed: %s\n", err.c_str());
        return false;
    }
    if (rb_->motorCount() < static_cast<size_t>(cfg.numActions))
    {
        std::fprintf(stderr, "[ERROR] Detected %zu motors, expected at least %d!\n",
                     rb_->motorCount(), cfg.numActions);
        return false;
    }
    for (int i = 0; i < cfg.numActions; ++i)
    {
        const int mIdx = cfg.mapIndex[static_cast<size_t>(i)];
        if (mIdx < 0 || mIdx >= static_cast<int>(rb_->motorCount()))
        {
            std::fprintf(stderr, "[ERROR] Invalid map_index[%d]=%d (total motors=%zu)\n",
                         i, mIdx, rb_->motorCount());
            return false;
        }
    }

    std::printf("[INFO] Waiting for valid initial motor feedback from %d motors (timeout=%.1f s)...\n",
                cfg.numActions, cfg.startupTimeout);
    const int maxAttempts = static_cast<int>(cfg.startupTimeout * 100.0);
    bool allValid = false;
    for (int attempt = 0; attempt < maxAttempts && !quit_.load(); ++attempt)
    {
        rb_->sendGetMotorStateCmd();
        allValid = true;
        for (int i = 0; i < cfg.numActions; ++i)
        {
            const int mIdx = cfg.mapIndex[static_cast<size_t>(i)];
            const auto ms = rb_->motor(static_cast<size_t>(mIdx))->getState();
            if (!std::isfinite(ms.position) || std::abs(ms.position) > 900.0f)
            {
                allValid = false;
                break;
            }
        }
        if (allValid)
        {
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    if (!allValid)
    {
        std::fprintf(stderr, "[ERROR] Timeout waiting for valid motor feedback!\n");
        return false;
    }

    {
        std::unique_lock<std::shared_timed_mutex> lk(mutex_);
        for (int i = 0; i < cfg.numActions; ++i)
        {
            const int mIdx = cfg.mapIndex[static_cast<size_t>(i)];
            const auto ms = rb_->motor(static_cast<size_t>(mIdx))->getState();
            robotJointPositions_[i] = core_.motorToRobotPos(i, static_cast<double>(ms.position));
            robotJointVelocities_[i] = core_.motorToRobotVel(i, static_cast<double>(ms.velocity));
            robotJointEfforts_[i] = static_cast<double>(ms.torque) * cfg.motorDirection[static_cast<size_t>(i)];
        }
        lastStateSec_ = monotonicNowSec();
        stateReceived_ = true;
    }

    directMotorMode_.store(DIRECT_RELAXED);
    pdThread_ = std::thread(&HighTorqueRLInference::pdControlLoop, this);
    std::printf("[INFO] Motor driver ready (%zu motors, PD loop @ %.1f Hz, initial mode = RELAXED).\n",
                rb_->motorCount(), cfg.pdCtrlFreq);
    return true;
}

void HighTorqueRLInference::pdControlLoop()
{
    const auto& cfg = core_.config();
    const auto period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(1.0 / cfg.pdCtrlFreq));
    auto nextTick = std::chrono::steady_clock::now();

    DirectMotorMode prevMode = DIRECT_RELAXED;
    double activeRampStartSec = 0.0;
    constexpr double kKpRampDurationSec = 0.35;
    constexpr double kHardwarePosLimitRad = 3.14;

    while (!quit_.load())
    {
        bool motorFault = false;
        {
            std::unique_lock<std::shared_timed_mutex> lk(mutex_);
            for (int i = 0; i < cfg.numActions; ++i)
            {
                const int mIdx = cfg.mapIndex[static_cast<size_t>(i)];
                const auto ms = rb_->motor(static_cast<size_t>(mIdx))->getState();
                if (ms.fault != 0)
                {
                    motorFault = true;
                }
                robotJointPositions_[i] = core_.motorToRobotPos(i, static_cast<double>(ms.position));
                robotJointVelocities_[i] = core_.motorToRobotVel(i, static_cast<double>(ms.velocity));
                robotJointEfforts_[i] = static_cast<double>(ms.torque) * cfg.motorDirection[static_cast<size_t>(i)];
            }
            lastStateSec_ = monotonicNowSec();
            stateReceived_ = true;
        }

        DirectMotorMode mode = directMotorMode_.load();

        if (mode == DIRECT_ACTIVE)
        {
            bool trip = false;
            if (cfg.faultProtectEnable && motorFault)
            {
                std::fprintf(stderr, "[ERROR] Motor fault protection triggered! Switching to damping.\n");
                trip = true;
            }
            if (!trip && cfg.tiltProtectEnable)
            {
                double gz = -1.0;
                {
                    std::shared_lock<std::shared_timed_mutex> lk(mutex_);
                    gz = projectedGravity_.z();
                }
                const double tiltRad = std::acos(std::clamp(-gz, -1.0, 1.0));
                if (tiltRad > cfg.maxTiltRad)
                {
                    std::fprintf(stderr,
                                 "[ERROR] Tilt protection triggered (tilt=%.2f rad > %.2f rad)! Switching to damping.\n",
                                 tiltRad, cfg.maxTiltRad);
                    trip = true;
                }
            }
            if (trip)
            {
                {
                    std::lock_guard<std::mutex> dlk(dampingMutex_);
                    dampingUntilSec_ = monotonicNowSec() + 0.3;
                }
                directMotorMode_.store(DIRECT_DAMPING);
                safetyTripped_.store(true);
                mode = DIRECT_DAMPING;
            }
        }

        if (mode == DIRECT_ACTIVE)
        {
            const double nowSec = monotonicNowSec();
            if (prevMode != DIRECT_ACTIVE)
            {
                activeRampStartSec = nowSec;
            }
            const double kpScale = std::clamp((nowSec - activeRampStartSec) / kKpRampDurationSec, 0.0, 1.0);

            Eigen::VectorXd rbtTarget(cfg.numActions);
            {
                std::lock_guard<std::mutex> tlk(targetMutex_);
                rbtTarget = directTargetRbtPos_;
            }

            for (int i = 0; i < cfg.numActions; ++i)
            {
                const size_t idx = static_cast<size_t>(i);
                const int mIdx = cfg.mapIndex[idx];
                const double clampedRbt = std::clamp(rbtTarget[i], -kHardwarePosLimitRad, kHardwarePosLimitRad);
                const float mtrPos = static_cast<float>(core_.robotToMotorPos(i, clampedRbt));
                rb_->motor(static_cast<size_t>(mIdx))->setPosVelTqeKpKd(
                    mtrPos, 0.0f, 0.0f,
                    static_cast<float>(cfg.kp[idx] * kpScale),
                    static_cast<float>(cfg.kd[idx]));
            }
            rb_->sendMotorCommands();
        }
        else if (mode == DIRECT_DAMPING)
        {
            sendProtectDamping();
            double until = 0.0;
            {
                std::lock_guard<std::mutex> dlk(dampingMutex_);
                until = dampingUntilSec_;
            }
            if (until > 0.0 && monotonicNowSec() >= until)
            {
                directMotorMode_.store(DIRECT_RELAXED);
            }
        }
        else
        {
            rb_->sendGetMotorStateCmd();
        }

        prevMode = mode;
        nextTick += period;
        const auto now = std::chrono::steady_clock::now();
        if (nextTick > now)
        {
            std::this_thread::sleep_until(nextTick);
        }
        else
        {
            nextTick = now;
        }
    }
}

bool HighTorqueRLInference::init()
{
    const auto& cfg = core_.config();

    monitorPub_.init(opts_.monitorHost, opts_.monitorPort);
    if (!cmdUdp_.bind(opts_.cmdPort, "127.0.0.1"))
    {
        std::fprintf(stderr, "[WARN] Could not bind command UDP port %u (remote CLI commands disabled).\n",
                     opts_.cmdPort);
    }

    if (opts_.enableJoystick)
    {
        joystick_.start(opts_.joyDevice);
    }

    if (!initImu())
    {
        return false;
    }

    if (!initMotorDriver())
    {
        return false;
    }

    if (!outputEnabled_)
    {
        std::printf("[INFO] DRY-RUN mode active: motors stay RELAXED (feedback only).\n");
    }

    std::printf("[INFO] Waiting for robot state and IMU data (timeout=%.1f s)...\n", cfg.startupTimeout);
    const int maxTicks = static_cast<int>(cfg.startupTimeout * 100.0);
    for (int tick = 0; tick < maxTicks && !quit_.load(); ++tick)
    {
        {
            std::shared_lock<std::shared_timed_mutex> lk(mutex_);
            if (stateReceived_ && imuReceived_)
            {
                break;
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    {
        std::shared_lock<std::shared_timed_mutex> lk(mutex_);
        if (!stateReceived_ || !imuReceived_)
        {
            std::fprintf(stderr, "[ERROR] Timeout waiting for sensor data! stateReceived=%d, imuReceived=%d\n",
                         stateReceived_ ? 1 : 0, imuReceived_ ? 1 : 0);
            return false;
        }
    }

    if (!loadPolicy())
    {
        std::fprintf(stderr, "[ERROR] Failed to load policy from %s\n", policyPath_.c_str());
        return false;
    }
    return true;
}

bool HighTorqueRLInference::loadPolicy()
{
#ifdef PLATFORM_ARM
    const auto& cfg = core_.config();
    int modelSize = 0;
    unsigned char* modelData = readFileData(policyPath_.c_str(), &modelSize);
    if (!modelData)
    {
        return false;
    }
    int ret = rknn_init(&ctx_, modelData, modelSize, 0, nullptr);
    std::free(modelData);
    if (ret < 0)
    {
        std::fprintf(stderr, "[ERROR] rknn_init failed! ret=%d\n", ret);
        return false;
    }
    rknnInitialized_ = true;

    ret = rknn_query(ctx_, RKNN_QUERY_IN_OUT_NUM, &ioNum_, sizeof(ioNum_));
    if (ret < 0 || ioNum_.n_input < 1 || ioNum_.n_output < 1)
    {
        std::fprintf(stderr, "[ERROR] Invalid RKNN IO count (ret=%d, in=%u, out=%u)\n",
                     ret, ioNum_.n_input, ioNum_.n_output);
        return false;
    }

    rknn_tensor_attr inputAttr;
    std::memset(&inputAttr, 0, sizeof(inputAttr));
    inputAttr.index = 0;
    if (rknn_query(ctx_, RKNN_QUERY_INPUT_ATTR, &inputAttr, sizeof(inputAttr)) == RKNN_SUCC)
    {
        std::printf("[INFO] RKNN input[0]: name=%s, n_elems=%u, type=%d, fmt=%d\n",
                    inputAttr.name, inputAttr.n_elems, inputAttr.type, inputAttr.fmt);
        if (static_cast<int>(inputAttr.n_elems) != cfg.totalObsDim())
        {
            std::fprintf(stderr, "[ERROR] RKNN input dim mismatch! model=%u, config=%d\n",
                         inputAttr.n_elems, cfg.totalObsDim());
            return false;
        }
    }

    rknn_tensor_attr outputAttr;
    std::memset(&outputAttr, 0, sizeof(outputAttr));
    outputAttr.index = 0;
    if (rknn_query(ctx_, RKNN_QUERY_OUTPUT_ATTR, &outputAttr, sizeof(outputAttr)) == RKNN_SUCC)
    {
        std::printf("[INFO] RKNN output[0]: name=%s, n_elems=%u, type=%d\n",
                    outputAttr.name, outputAttr.n_elems, outputAttr.type);
        if (static_cast<int>(outputAttr.n_elems) != cfg.numActions)
        {
            std::fprintf(stderr, "[ERROR] RKNN output dim mismatch! model=%u, config=%d\n",
                         outputAttr.n_elems, cfg.numActions);
            return false;
        }
    }

    std::memset(rknnInputs_, 0, sizeof(rknnInputs_));
    rknnInputs_[0].index = 0;
    rknnInputs_[0].size = static_cast<uint32_t>(cfg.totalObsDim() * sizeof(float));
    rknnInputs_[0].pass_through = false;
    rknnInputs_[0].type = RKNN_TENSOR_FLOAT32;
    rknnInputs_[0].fmt = RKNN_TENSOR_NHWC;

    std::memset(rknnOutputs_, 0, sizeof(rknnOutputs_));
    rknnOutputs_[0].want_float = true;
    return true;
#else
    std::fprintf(stderr, "[ERROR] Built without PLATFORM_ARM / librknnrt (cannot run .rknn on x86 host).\n");
    return false;
#endif
}

bool HighTorqueRLInference::runRknnInference(const float* obs, int obsSize, float* rawActionOut, int actionSize)
{
#ifdef PLATFORM_ARM
    rknnInputs_[0].buf = const_cast<float*>(obs);
    rknnInputs_[0].size = static_cast<uint32_t>(obsSize * sizeof(float));
    int ret = rknn_inputs_set(ctx_, ioNum_.n_input, rknnInputs_);
    if (ret != RKNN_SUCC)
    {
        std::fprintf(stderr, "[ERROR] rknn_inputs_set failed: ret=%d\n", ret);
        return false;
    }

    ret = rknn_run(ctx_, nullptr);
    if (ret != RKNN_SUCC)
    {
        std::fprintf(stderr, "[ERROR] rknn_run failed: ret=%d\n", ret);
        return false;
    }

    ret = rknn_outputs_get(ctx_, ioNum_.n_output, rknnOutputs_, nullptr);
    if (ret != RKNN_SUCC)
    {
        std::fprintf(stderr, "[ERROR] rknn_outputs_get failed: ret=%d\n", ret);
        return false;
    }

    const float* outputData = static_cast<const float*>(rknnOutputs_[0].buf);
    for (int i = 0; i < actionSize; ++i)
    {
        if (!std::isfinite(outputData[i]))
        {
            std::fprintf(stderr, "[ERROR] RKNN output[%d] is non-finite! Holding previous action.\n", i);
            rknn_outputs_release(ctx_, ioNum_.n_output, rknnOutputs_);
            return false;
        }
        rawActionOut[i] = outputData[i];
    }

    rknn_outputs_release(ctx_, ioNum_.n_output, rknnOutputs_);
    return true;
#else
    (void)obs;
    (void)obsSize;
    (void)rawActionOut;
    (void)actionSize;
    return false;
#endif
}

void HighTorqueRLInference::syncSensorToCore()
{
    const auto& cfg = core_.config();
    std::shared_lock<std::shared_timed_mutex> lk(mutex_);
    core_.updateJointState(robotJointPositions_.data(), robotJointVelocities_.data(), cfg.numActions);
    core_.updateImu(quat_.w(), quat_.x(), quat_.y(), quat_.z(),
                    baseAngVel_[0], baseAngVel_[1], baseAngVel_[2]);
}

bool HighTorqueRLInference::isSensorDataFresh(std::string& reason)
{
    const auto& cfg = core_.config();
    std::shared_lock<std::shared_timed_mutex> lk(mutex_);
    if (!stateReceived_ || !imuReceived_ || lastStateSec_ <= 0.0 || lastImuSec_ <= 0.0)
    {
        reason = "waiting for initial motor/IMU feedback";
        return false;
    }
    const double now = monotonicNowSec();
    const double stateAge = now - lastStateSec_;
    const double imuAge = now - lastImuSec_;
    if (stateAge > cfg.stateTimeout)
    {
        std::ostringstream oss;
        oss << "motor state stale (" << stateAge << " s > " << cfg.stateTimeout << " s)";
        reason = oss.str();
        return false;
    }
    if (imuAge > cfg.stateTimeout)
    {
        std::ostringstream oss;
        oss << "imu stale (" << imuAge << " s > " << cfg.stateTimeout << " s)";
        reason = oss.str();
        return false;
    }
    for (int i = 0; i < cfg.numActions; ++i)
    {
        if (!std::isfinite(robotJointPositions_[i]) || !std::isfinite(robotJointVelocities_[i]))
        {
            reason = "non-finite joint state";
            return false;
        }
    }
    if (!baseAngVel_.allFinite() || !projectedGravity_.allFinite())
    {
        reason = "non-finite IMU state";
        return false;
    }
    return true;
}

void HighTorqueRLInference::enableRealOutput()
{
    if (!core_.config().allowRealOutput)
    {
        std::fprintf(stderr, "[WARN] Real output handover rejected: allow_real_output=false.\n");
        return;
    }
    if (outputEnabled_)
    {
        std::printf("[INFO] Real command output is already ENABLED.\n");
        return;
    }
    std::string reason;
    if (!isSensorDataFresh(reason))
    {
        std::fprintf(stderr, "[ERROR] Cannot enable real output: %s\n", reason.c_str());
        return;
    }

    core_.resetToNotReady();
    safetyTripped_.store(false);
    directMotorMode_.store(DIRECT_RELAXED);
    outputEnabled_ = true;

    std::printf("[WARN] Command output ENABLED (REAL). Dry-run preview cleared; state -> NOT_READY. "
                "Trigger reset (P / Joy X / cmd 'reset') from measured pose before STANDBY/RUNNING.\n");
    std::fflush(stdout);
}

void HighTorqueRLInference::disableRealOutput()
{
    const bool wasActiveDirect = (directMotorMode_.load() == DIRECT_ACTIVE);
    core_.resetToNotReady();
    outputEnabled_ = false;
    if (wasActiveDirect)
    {
        {
            std::lock_guard<std::mutex> dlk(dampingMutex_);
            dampingUntilSec_ = monotonicNowSec() + 0.3;
        }
        directMotorMode_.store(DIRECT_DAMPING);
    }
    else
    {
        directMotorMode_.store(DIRECT_RELAXED);
    }
    std::printf("[INFO] Command output DISABLED. Switched to DRY-RUN mode (state -> NOT_READY).\n");
    std::fflush(stdout);
}

void HighTorqueRLInference::beginReset()
{
    syncSensorToCore();
    int maxDeltaIdx = 0;
    double maxDelta = 0.0;
    const double duration = core_.beginReset(monotonicNowSec(), &maxDeltaIdx, &maxDelta);

    const auto& cfg = core_.config();
    const char* maxJointName = (maxDeltaIdx < static_cast<int>(cfg.jointNames.size()))
                                   ? cfg.jointNames[static_cast<size_t>(maxDeltaIdx)].c_str()
                                   : "unknown";
    if (outputEnabled_)
    {
        setDirectMotorTarget(core_.resetStartPos());
        std::printf("[INFO] State -> RESETTING (REAL OUTPUT, %.2f s smoothstep, max_delta=%.3f rad on %s: %.3f -> %.3f).\n",
                    duration, maxDelta, maxJointName,
                    core_.resetStartPos()[static_cast<size_t>(maxDeltaIdx)],
                    core_.resetTargetPos()[static_cast<size_t>(maxDeltaIdx)]);
    }
    else
    {
        std::printf("[INFO] State -> RESETTING (DRY RUN preview, %.2f s smoothstep, max_delta=%.3f rad on %s; motors RELAXED).\n",
                    duration, maxDelta, maxJointName);
    }
    std::fflush(stdout);
}

void HighTorqueRLInference::toggleRunning()
{
    if (core_.state() == PolicyState::STANDBY)
    {
        if (outputEnabled_)
        {
            std::string reason;
            if (!isSensorDataFresh(reason))
            {
                std::fprintf(stderr, "[ERROR] Cannot enter RUNNING: %s\n", reason.c_str());
                return;
            }
        }
        core_.toggleRunning();
        std::printf("[INFO] State transition: STANDBY -> RUNNING (%s).\n",
                    outputEnabled_ ? "REAL OUTPUT" : "DRY RUN");
    }
    else if (core_.state() == PolicyState::RUNNING)
    {
        core_.toggleRunning();
        std::printf("[INFO] State transition: RUNNING -> STANDBY (%s).\n",
                    outputEnabled_ ? "REAL OUTPUT" : "DRY RUN");
    }
    else
    {
        std::fprintf(stderr, "[WARN] Policy requires completed reset (STANDBY). Current state: %s.\n",
                     policyStateToString(core_.state()));
    }
    std::fflush(stdout);
}

void HighTorqueRLInference::handleKeyboardInput(char key)
{
    if (key == 0)
    {
        return;
    }
    if (key == ' ')
    {
        std::printf("[WARN] Space pressed: damping stop and exiting...\n");
        if (directMotorMode_.load() == DIRECT_ACTIVE)
        {
            std::lock_guard<std::mutex> dlk(dampingMutex_);
            dampingUntilSec_ = 0.0;
            directMotorMode_.store(DIRECT_DAMPING);
        }
        quit_.store(true);
        return;
    }
    if (key == '9') { enableRealOutput(); return; }
    if (key == '0') { disableRealOutput(); return; }
    if (key == 'p' || key == 'P') { beginReset(); return; }
    if (key == 'r' || key == 'R') { toggleRunning(); return; }

    if (core_.state() == PolicyState::RUNNING)
    {
        Eigen::Vector3d cmd = core_.command();
        bool velChanged = true;
        switch (key)
        {
            case 'w': case 'W': cmd[0] += 0.1; break;
            case 's': case 'S': cmd[0] -= 0.1; break;
            case 'a': case 'A': cmd[1] += 0.1; break;
            case 'd': case 'D': cmd[1] -= 0.1; break;
            case 'q': case 'Q': cmd[2] += 0.1; break;
            case 'e': case 'E': cmd[2] -= 0.1; break;
            case 'x': case 'X': cmd.setZero(); break;
            default: velChanged = false; break;
        }
        if (velChanged)
        {
            core_.setCommand(cmd[0], cmd[1], cmd[2]);
            lastCmdVelSec_ = monotonicNowSec();
            const Eigen::Vector3d clamped = core_.command();
            std::printf("[INFO] Velocity command: vx=%.2f, vy=%.2f, dyaw=%.2f\n",
                        clamped[0], clamped[1], clamped[2]);
            std::fflush(stdout);
        }
    }
}

void HighTorqueRLInference::handleControlCommand(const std::string& rawCmd)
{
    // Support velocity command: "vel <vx> <vy> <dyaw>"
    {
        std::istringstream iss(rawCmd);
        std::string head;
        if ((iss >> head) && (head == "vel" || head == "cmd_vel"))
        {
            double vx = 0.0, vy = 0.0, dyaw = 0.0;
            if (iss >> vx >> vy >> dyaw)
            {
                core_.setCommand(vx, vy, dyaw);
                lastCmdVelSec_ = monotonicNowSec();
                const Eigen::Vector3d c = core_.command();
                std::printf("[INFO] UDP cmd_vel: vx=%.2f, vy=%.2f, dyaw=%.2f\n", c[0], c[1], c[2]);
                return;
            }
        }
    }

    std::string cmd;
    cmd.reserve(rawCmd.size());
    for (unsigned char c : rawCmd)
    {
        if (!std::isspace(c))
        {
            cmd.push_back(static_cast<char>(std::tolower(c)));
        }
    }
    if (cmd.empty())
    {
        return;
    }

    if (cmd == "enable" || cmd == "handover" || cmd == "real")
    {
        enableRealOutput();
    }
    else if (cmd == "disable" || cmd == "dry_run" || cmd == "dry")
    {
        disableRealOutput();
    }
    else if (cmd == "reset")
    {
        beginReset();
    }
    else if (cmd == "toggle")
    {
        toggleRunning();
    }
    else if (cmd == "run")
    {
        if (core_.state() == PolicyState::STANDBY)
        {
            toggleRunning();
        }
        else if (core_.state() != PolicyState::RUNNING)
        {
            std::fprintf(stderr, "[WARN] cmd 'run' ignored in state %s (reset to STANDBY first).\n",
                         policyStateToString(core_.state()));
        }
    }
    else if (cmd == "standby")
    {
        if (core_.state() == PolicyState::RUNNING)
        {
            toggleRunning();
        }
    }
    else if (cmd == "stop" || cmd == "quit")
    {
        std::printf("[INFO] Received UDP command '%s', stopping...\n", cmd.c_str());
        quit_.store(true);
    }
    else
    {
        std::fprintf(stderr, "[WARN] Unknown command '%s'. Supported: enable, disable, reset, run, standby, toggle, stop, vel vx vy dyaw.\n",
                     cmd.c_str());
    }
}

void HighTorqueRLInference::pollUdpCommands()
{
    if (!cmdUdp_.isOpen())
    {
        return;
    }
    char buf[256];
    for (int i = 0; i < 8; ++i)
    {
        ssize_t n = cmdUdp_.recvFrom(buf, sizeof(buf) - 1, 0);
        if (n <= 0)
        {
            break;
        }
        buf[n] = '\0';
        pendingControlCmds_.emplace_back(buf, static_cast<size_t>(n));
    }
}

void HighTorqueRLInference::handleJoyInput(double& lastTriggerSec)
{
    hightorque_hw::JoystickState joy;
    if (!joystick_.getState(joy))
    {
        return;
    }

    auto btn = [&joy](int idx) -> bool {
        return idx >= 0 && idx < static_cast<int>(joy.buttons.size()) &&
               joy.buttons[static_cast<size_t>(idx)] == 1;
    };

    const bool startPressed = btn(joyBtnStart_);
    const bool xPressed     = btn(joyBtnX_);
    const bool aPressed     = btn(joyBtnA_);
    const bool backPressed  = btn(joyBtnBack_);

    if (backPressed)
    {
        std::printf("[WARN] Joystick BACK pressed: damping stop and exiting...\n");
        if (directMotorMode_.load() == DIRECT_ACTIVE)
        {
            std::lock_guard<std::mutex> dlk(dampingMutex_);
            dampingUntilSec_ = 0.0;
            directMotorMode_.store(DIRECT_DAMPING);
        }
        quit_.store(true);
        return;
    }

    const bool startRising = startPressed && !prevJoyBtnStart_;
    const bool xRising     = xPressed && !prevJoyBtnX_;
    const bool aRising     = aPressed && !prevJoyBtnA_;
    prevJoyBtnStart_ = startPressed;
    prevJoyBtnX_     = xPressed;
    prevJoyBtnA_     = aPressed;

    const double nowSec = monotonicNowSec();
    if ((nowSec - lastTriggerSec) > 0.5)
    {
        if (startRising)
        {
            lastTriggerSec = nowSec;
            enableRealOutput();
            return;
        }
        if (xRising)
        {
            lastTriggerSec = nowSec;
            beginReset();
            return;
        }
        if (aRising)
        {
            lastTriggerSec = nowSec;
            toggleRunning();
            return;
        }
    }

    const auto& cfg = core_.config();
    if (cfg.joyVelEnable && core_.state() == PolicyState::RUNNING &&
        (lastCmdVelSec_ <= 0.0 || (nowSec - lastCmdVelSec_) > 0.5))
    {
        auto axis = [&joy](int idx) -> double {
            if (idx < 0 || idx >= static_cast<int>(joy.axes.size())) return 0.0;
            double v = joy.axes[static_cast<size_t>(idx)];
            return (std::abs(v) < 0.08) ? 0.0 : v;
        };
        const double sx   = axis(joyVelXAxis_);
        const double sy   = axis(joyVelYAxis_);
        const double syaw = axis(joyVelYawAxis_);
        const double vx   = (sx >= 0.0) ? (sx * cfg.cmdVelXMax) : (-sx * cfg.cmdVelXMin);
        const double vy   = (sy >= 0.0) ? (sy * cfg.cmdVelYMax) : (-sy * cfg.cmdVelYMin);
        const double vyaw = (syaw >= 0.0) ? (syaw * cfg.cmdVelYawMax) : (-syaw * cfg.cmdVelYawMin);
        core_.setCommand(vx, vy, vyaw);
    }
}

void HighTorqueRLInference::run()
{
    const auto& cfg = core_.config();
    std::unique_ptr<KeyboardInput> keyboard;
    if (cfg.enableKeyboard)
    {
        keyboard = std::make_unique<KeyboardInput>();
    }

    std::printf("[INFO] Ready. Backend: native C++ (0-ROS) | Mode: %s | State: NOT_READY\n",
                outputEnabled_ ? "REAL OUTPUT" : "DRY RUN (output OFF)");
    std::printf("  Joystick : START=enable real output, X=reset->STANDBY, A=STANDBY<->RUNNING, BACK=damping stop & exit\n");
    if (keyboard && keyboard->isActive())
    {
        std::printf("  Keyboard : 9=enable real output, P=reset->STANDBY, R=STANDBY<->RUNNING, "
                    "W/S/A/D/Q/E/X=cmd_vel, Space/Ctrl+C=damping stop & exit (0=disarm to dry-run)\n");
        std::printf("  Dry seq  : P -> wait -> R (no 9). Real seq: 9 -> P -> wait -> R. Space: E-stop & exit.\n");
    }
    std::printf("  UDP cmd  : echo 'reset' | nc -u -w1 127.0.0.1 %u "
                "(enable|disable|reset|run|standby|toggle|stop|vel vx vy dyaw)\n",
                opts_.cmdPort);
    std::fflush(stdout);

    if (!outputEnabled_ && cfg.autoDryRun)
    {
        std::printf("[INFO] auto_dry_run=true: starting automatic dry-run reset preview...\n");
        beginReset();
    }

    const auto period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(1.0 / cfg.rlCtrlFreq));
    auto nextTick = std::chrono::steady_clock::now();
    double lastTriggerSec = 0.0;

    auto inferCb = [this](const float* obs, int obsSize, float* rawOut, int actionSize) {
        return this->runRknnInference(obs, obsSize, rawOut, actionSize);
    };

    while (!quit_.load())
    {
        if (safetyTripped_.exchange(false))
        {
            std::fprintf(stderr, "[ERROR] PD safety protection tripped! Disarming to DRY-RUN (NOT_READY).\n");
            core_.resetToNotReady();
            outputEnabled_ = false;
        }

        if (keyboard)
        {
            const char key = keyboard->readKey();
            if (key != 0)
            {
                handleKeyboardInput(key);
            }
        }

        pollUdpCommands();
        while (!pendingControlCmds_.empty())
        {
            std::string cmd = pendingControlCmds_.front();
            pendingControlCmds_.pop_front();
            handleControlCommand(cmd);
        }

        handleJoyInput(lastTriggerSec);

        if (quit_.load())
        {
            break;
        }

        publishDirectRobotState();
        const Eigen::Vector3d cmdNow = core_.command();
        monitorPub_.publishEnable(outputEnabled_, policyStateToString(core_.state()),
                                  cmdNow[0], cmdNow[1], cmdNow[2]);

        if (core_.state() != PolicyState::NOT_READY)
        {
            syncSensorToCore();
            PolicyStepResult res = core_.step(monotonicNowSec(), inferCb);

            if (res.nonFiniteError)
            {
                std::fprintf(stderr, "[ERROR] PolicyCore produced non-finite target; disarming/skipping.\n");
                if (outputEnabled_)
                {
                    disableRealOutput();
                }
                else if (core_.state() == PolicyState::RESETTING)
                {
                    core_.resetToNotReady();
                }
            }
            else
            {
                if (res.hasTarget)
                {
                    const char* stateLabel = policyStateToString(res.state);
                    if (outputEnabled_)
                    {
                        monitorPub_.publishTarget(res.targetRbtPos, stateLabel, false);
                        setDirectMotorTarget(res.targetRbtPos);
                    }
                    else
                    {
                        monitorPub_.publishTarget(res.targetRbtPos, stateLabel, true);
                    }
                }

                if (res.resetCompleted)
                {
                    std::printf("[INFO] Reset complete (%.2f s). State: RESETTING -> STANDBY (%s).\n",
                                core_.effectiveResetDuration(), outputEnabled_ ? "REAL OUTPUT" : "DRY RUN");
                    if (!outputEnabled_ && cfg.autoDryRun)
                    {
                        core_.toggleRunning();
                        std::printf("[INFO] auto_dry_run=true: State: STANDBY -> RUNNING (DRY RUN).\n");
                    }
                    std::fflush(stdout);
                }
            }
        }

        nextTick += period;
        const auto now = std::chrono::steady_clock::now();
        if (nextTick > now)
        {
            std::this_thread::sleep_until(nextTick);
        }
        else
        {
            nextTick = now;
        }
    }

    keyboard.reset();
    monitorPub_.publishEnable(false, "STOPPED", 0.0, 0.0, 0.0);
    stopControlAndDamp();
}

} // namespace hightorque_rl_inference
