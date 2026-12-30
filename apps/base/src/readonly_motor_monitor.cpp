// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#include "readonly_motor_monitor.h"
#include "hightorque_hw/motor_driver.h"
#include "pi_common/joint_map.h"
#include "pi_common/loop_scheduler.h"
#include "pi_common/motor_servo.h"
#include "pi_common/sys_utils.h"

#include <cmath>
#include <cstdio>
#include <vector>

namespace pi_base
{

ReadOnlyMotorMonitor::ReadOnlyMotorMonitor(std::string configFile,
                                           std::string robotParamFile,
                                           const pi_common::MonitorPublisher* monitorPub,
                                           double rateHz)
    : configFile_(std::move(configFile)),
      robotParamFile_(std::move(robotParamFile)),
      monitorPub_(monitorPub),
      rateHz_(rateHz > 1.0 ? rateHz : 50.0)
{
}

ReadOnlyMotorMonitor::~ReadOnlyMotorMonitor() { stop(); }

bool ReadOnlyMotorMonitor::isRunning() const { return active_.load(); }

bool ReadOnlyMotorMonitor::getMotorOnline(std::vector<uint8_t>& out, double maxAgeSec) const
{
    std::lock_guard<std::mutex> lk(statusMutex_);
    if (motorOnline_.empty() || (pi_common::monotonicNowSec() - motorOnlineSec_) > maxAgeSec) return false;
    out = motorOnline_;
    return true;
}

void ReadOnlyMotorMonitor::startIfNeeded()
{
    std::lock_guard<std::mutex> lk(mutex_);
    if (active_.load()) return;
    if (worker_.joinable()) worker_.join();
    const double now = pi_common::monotonicNowSec();
    if (now - lastStartAttemptSec_ < 1.5) return;
    lastStartAttemptSec_ = now;
    stopRequested_.store(false);
    active_.store(true);
    worker_ = std::thread(&ReadOnlyMotorMonitor::runLoop, this);
}

void ReadOnlyMotorMonitor::stop()
{
    std::lock_guard<std::mutex> lk(mutex_);
    stopRequested_.store(true);
    if (worker_.joinable()) worker_.join();
    active_.store(false);
}

void ReadOnlyMotorMonitor::runLoop()
{
    pi_common::JointMapConfig jointMap;
    try
    {
        jointMap = pi_common::JointMapConfig::loadFromConfig(configFile_);
    }
    catch (const std::exception& e)
    {
        std::fprintf(stderr, "[pi_base] Read-only motor monitor config error: %s\n", e.what());
        active_.store(false);
        return;
    }

    hightorque_hw::MotorRobot rb;
    std::string err;
    if (!rb.init(robotParamFile_, &stopRequested_, &err))
    {
        if (!stopRequested_.load())
        {
            std::fprintf(stderr, "[pi_base] Read-only motor monitor init failed: %s\n", err.c_str());
        }
        active_.store(false);
        return;
    }

    if (!jointMap.validateMotorCount(rb.motorCount(), &err))
    {
        std::fprintf(stderr, "[pi_base] Read-only motor monitor mapping error: %s\n", err.c_str());
        rb.shutdown();
        active_.store(false);
        return;
    }

    std::printf("[pi_base] Read-only motor monitor started @ %.1f Hz (motors RELAXED).\n", rateHz_);
    std::fflush(stdout);

    auto cycle = pi_common::LoopScheduler<>::fromHz(rateHz_);
    const size_t n = static_cast<size_t>(jointMap.numJoints);
    std::vector<double> q(n, 0.0), dq(n, 0.0), tau(n, 0.0);
    std::vector<uint8_t> online;

    while (!stopRequested_.load())
    {
        rb.sendGetMotorStateCmd();
        const bool allValid = pi_common::readMappedMotorStates(rb, jointMap, q, dq, tau, &online);
        {
            std::lock_guard<std::mutex> lk(statusMutex_);
            motorOnline_ = online;
            motorOnlineSec_ = pi_common::monotonicNowSec();
        }
        if (monitorPub_)
        {
            if (allValid) monitorPub_->publishState(q, dq, tau);
            monitorPub_->publishEnable(false, "IDLE", 0.0, 0.0, 0.0);
        }
        cycle.sleep();
    }

    std::printf("[pi_base] Releasing motor serial bus cleanly...\n");
    std::fflush(stdout);
    rb.shutdown();
    active_.store(false);
}

} // namespace pi_base
