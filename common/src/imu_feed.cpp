#include "pi_common/imu_feed.h"
#include "pi_common/sys_utils.h"

#include <chrono>
#include <cmath>
#include <cstdio>

namespace pi_common
{

bool ImuFeed::ingestSample(const hightorque_hw::ImuSample& s, bool relay)
{
    if (!s.valid || !std::isfinite(s.qw) || !std::isfinite(s.qx) || !std::isfinite(s.qy) || !std::isfinite(s.qz) ||
        !std::isfinite(s.gxRadS) || !std::isfinite(s.gyRadS) || !std::isfinite(s.gzRadS))
    {
        return false;
    }

    double pgx = 0.0, pgy = 0.0, pgz = -1.0;
    const double n2 = s.qw * s.qw + s.qx * s.qx + s.qy * s.qy + s.qz * s.qz;
    if (n2 > 1e-12)
    {
        const double inv = 1.0 / std::sqrt(n2);
        const double w = s.qw * inv, x = s.qx * inv, y = s.qy * inv, z = s.qz * inv;
        pgx = 2.0 * (w * y - x * z);
        pgy = -2.0 * (w * x + y * z);
        pgz = 2.0 * (x * x + y * y) - 1.0;
    }

    {
        std::lock_guard<std::mutex> lk(mutex_);
        latest_ = {true, monotonicNowSec(), s.qw, s.qx, s.qy, s.qz, s.gxRadS, s.gyRadS, s.gzRadS, pgx, pgy, pgz};
    }
    if (relay && relayCb_) relayCb_(s);
    return true;
}

void ImuFeed::udpLoop()
{
    ImuUdpPacket pkt{};
    while (udpRunning_.load() && !(externalQuit_ && externalQuit_->load()))
    {
        if (udp_.recvFrom(&pkt, sizeof(pkt), 20) == static_cast<ssize_t>(sizeof(pkt)) && pkt.magic == 0x494D5531)
        {
            hightorque_hw::ImuSample s{pkt.timestampSec, pkt.qw, pkt.qx, pkt.qy, pkt.qz,
                                       pkt.rollRad, pkt.pitchRad, pkt.yawRad,
                                       pkt.gxRadS, pkt.gyRadS, pkt.gzRadS,
                                       pkt.axMS2, pkt.ayMS2, pkt.azMS2, true};
            ingestSample(s, false);
        }
    }
}

bool ImuFeed::start(const ImuFeedConfig& cfg, std::atomic<bool>* externalQuit,
                    RelayCallback relayCb, std::string* errOut)
{
    stop();
    externalQuit_ = externalQuit;
    relayCb_ = std::move(relayCb);
    {
        std::lock_guard<std::mutex> lk(mutex_);
        latest_ = ImuSnapshot{};
    }

    if (cfg.source == "auto" || cfg.source == "udp")
    {
        if (udp_.bind(cfg.udpPort, "127.0.0.1"))
        {
            udpRunning_.store(true);
            udpThread_ = std::thread(&ImuFeed::udpLoop, this);
            if (cfg.source == "udp") return true;
            for (int i = 0; i < 40 && !(externalQuit_ && externalQuit_->load()); ++i)
            {
                ImuSnapshot snap;
                if (getLatest(snap)) return true;
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
            udpRunning_.store(false);
            if (udpThread_.joinable()) udpThread_.join();
            udp_.close();
        }
        else if (cfg.source == "udp")
        {
            if (errOut) *errOut = "Failed to bind IMU UDP port " + std::to_string(cfg.udpPort);
            return false;
        }
    }

    std::string serErr;
    if (!serial_.start(cfg.serialPort, cfg.baudrate,
                       [this](const hightorque_hw::ImuSample& s) { ingestSample(s, true); }, &serErr))
    {
        if (errOut) *errOut = "Failed to open Yesense IMU " + cfg.serialPort + ": " + serErr;
        return false;
    }
    return true;
}

void ImuFeed::stop()
{
    udpRunning_.store(false);
    if (udpThread_.joinable()) udpThread_.join();
    udp_.close();
    serial_.stop();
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
