// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#pragma once

#include "pi_common/monitor_publisher.h"

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace pi_base
{

class ReadOnlyMotorMonitor
{
public:
    ReadOnlyMotorMonitor(std::string configFile,
                         std::string robotParamFile,
                         const pi_common::MonitorPublisher* monitorPub,
                         double rateHz = 50.0);
    ~ReadOnlyMotorMonitor();

    ReadOnlyMotorMonitor(const ReadOnlyMotorMonitor&) = delete;
    ReadOnlyMotorMonitor& operator=(const ReadOnlyMotorMonitor&) = delete;

    bool isRunning() const;
    bool getMotorOnline(std::vector<uint8_t>& out, double maxAgeSec = 1.0) const;
    void startIfNeeded();
    void stop();

private:
    void runLoop();

    std::string configFile_;
    std::string robotParamFile_;
    const pi_common::MonitorPublisher* monitorPub_{nullptr};
    double rateHz_{50.0};

    mutable std::mutex mutex_;
    std::thread worker_;
    std::atomic<bool> stopRequested_{false};
    std::atomic<bool> active_{false};
    double lastStartAttemptSec_{0.0};

    mutable std::mutex statusMutex_;
    std::vector<uint8_t> motorOnline_;
    double motorOnlineSec_{0.0};
};

} // namespace pi_base
