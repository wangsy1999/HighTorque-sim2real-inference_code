// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#include "pi_common/imu_feed.h"
#include "pi_common/control_safety.h"
#include "pi_common/sys_utils.h"

#include <cmath>

namespace pi_common
{

bool ImuFeed::ingestSample(const hightorque_hw::ImuSample& s)
{
    if (!s.valid || !std::isfinite(s.qw) || !std::isfinite(s.qx) || !std::isfinite(s.qy) || !std::isfinite(s.qz) ||
        !std::isfinite(s.gxRadS) || !std::isfinite(s.gyRadS) || !std::isfinite(s.gzRadS))
    {
        return false;
    }

    double pgx = 0.0, pgy = 0.0, pgz = -1.0;
    projectedGravityFromQuat(s.qw, s.qx, s.qy, s.qz, pgx, pgy, pgz);

    const double roll = std::isfinite(s.rollRad) ? s.rollRad : 0.0;
    const double pitch = std::isfinite(s.pitchRad) ? s.pitchRad : 0.0;
    const double yaw = std::isfinite(s.yawRad) ? s.yawRad : 0.0;
    const double ax = std::isfinite(s.axMS2) ? s.axMS2 : 0.0;
    const double ay = std::isfinite(s.ayMS2) ? s.ayMS2 : 0.0;
    const double az = std::isfinite(s.azMS2) ? s.azMS2 : 9.81;

    std::lock_guard<std::mutex> lk(mutex_);
    latest_ = {true, monotonicNowSec(),
               s.qw, s.qx, s.qy, s.qz,
               roll, pitch, yaw,
               s.gxRadS, s.gyRadS, s.gzRadS,
               ax, ay, az,
               pgx, pgy, pgz};
    return true;
}

void ImuFeed::udpLoop()
{
    setCurrentThreadRealtime(70, "pi_imu_rx");
    ImuUdpPacket pkt{};
    while (udpRunning_.load() && !(externalQuit_ && externalQuit_->load()))
    {
        if (udp_.recvFrom(&pkt, sizeof(pkt), 20) == static_cast<ssize_t>(sizeof(pkt)) && pkt.magic == 0x494D5531)
        {
            hightorque_hw::ImuSample s{pkt.timestampSec, pkt.qw, pkt.qx, pkt.qy, pkt.qz,
                                       pkt.rollRad, pkt.pitchRad, pkt.yawRad,
                                       pkt.gxRadS, pkt.gyRadS, pkt.gzRadS,
                                       pkt.axMS2, pkt.ayMS2, pkt.azMS2, true};
            ingestSample(s);
        }
    }
}

bool ImuFeed::start(uint16_t udpPort, std::atomic<bool>* externalQuit, std::string* errOut)
{
    stop();
    externalQuit_ = externalQuit;
    {
        std::lock_guard<std::mutex> lk(mutex_);
        latest_ = ImuSnapshot{};
    }

    if (!udp_.bind(udpPort, "127.0.0.1"))
    {
        if (errOut) *errOut = "Failed to bind IMU UDP port " + std::to_string(udpPort);
        return false;
    }
    udpRunning_.store(true);
    udpThread_ = std::thread(&ImuFeed::udpLoop, this);
    return true;
}

void ImuFeed::stop()
{
    udpRunning_.store(false);
    if (udpThread_.joinable()) udpThread_.join();
    udp_.close();
}

bool ImuFeed::getLatest(ImuSnapshot& out) const
{
    std::lock_guard<std::mutex> lk(mutex_);
    out = latest_;
    return latest_.received;
}

double ImuFeed::latestProjectedGravityZ() const
{
    std::lock_guard<std::mutex> lk(mutex_);
    return latest_.projGz;
}

} // namespace pi_common
