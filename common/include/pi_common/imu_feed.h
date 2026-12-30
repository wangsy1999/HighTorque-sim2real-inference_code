// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#pragma once

#include "hightorque_hw/yesense_imu.h"
#include "pi_common/monitor_publisher.h"

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>

namespace pi_common
{

struct ImuSnapshot
{
    bool received{false};
    double timestampSec{0.0};
    double qw{1.0}, qx{0.0}, qy{0.0}, qz{0.0};
    double rollRad{0.0}, pitchRad{0.0}, yawRad{0.0};
    double gxRadS{0.0}, gyRadS{0.0}, gzRadS{0.0};
    double axMS2{0.0}, ayMS2{0.0}, azMS2{9.81};
    double projGx{0.0}, projGy{0.0}, projGz{-1.0};
};

// Receives IMU telemetry from resident pi_base over loopback UDP (no direct serial bypass).
class ImuFeed
{
public:
    ImuFeed() = default;
    ~ImuFeed() { stop(); }
    ImuFeed(const ImuFeed&) = delete;
    ImuFeed& operator=(const ImuFeed&) = delete;

    bool start(uint16_t udpPort, std::atomic<bool>* externalQuit = nullptr, std::string* errOut = nullptr);
    void stop();

    bool getLatest(ImuSnapshot& out) const;
    double latestProjectedGravityZ() const;
    bool ingestSample(const hightorque_hw::ImuSample& sample);

private:
    void udpLoop();

    UdpReceiver udp_;
    std::thread udpThread_;
    std::atomic<bool> udpRunning_{false};
    std::atomic<bool>* externalQuit_{nullptr};
    mutable std::mutex mutex_;
    ImuSnapshot latest_;
};

} // namespace pi_common
