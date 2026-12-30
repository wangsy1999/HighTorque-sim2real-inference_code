#pragma once

#include "hightorque_hw/yesense_imu.h"
#include "pi_common/monitor_publisher.h"

#include <atomic>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <thread>

namespace pi_common
{

struct ImuFeedConfig
{
    std::string source{"auto"};
    std::string serialPort{"/dev/ttyS7"};
    uint32_t baudrate{460800};
    uint16_t udpPort{kDefaultImuUdpPort};
};

struct ImuSnapshot
{
    bool received{false};
    double timestampSec{0.0};
    double qw{1.0}, qx{0.0}, qy{0.0}, qz{0.0};
    double gxRadS{0.0}, gyRadS{0.0}, gzRadS{0.0};
    double projGx{0.0}, projGy{0.0}, projGz{-1.0};
};

class ImuFeed
{
public:
    using RelayCallback = std::function<void(const hightorque_hw::ImuSample&)>;

    ImuFeed() = default;
    ~ImuFeed() { stop(); }
    ImuFeed(const ImuFeed&) = delete;
    ImuFeed& operator=(const ImuFeed&) = delete;

    bool start(const ImuFeedConfig& cfg, std::atomic<bool>* externalQuit = nullptr,
               RelayCallback relayCb = nullptr, std::string* errOut = nullptr);
    void stop();

    bool getLatest(ImuSnapshot& out) const;
    double latestProjectedGravityZ() const;
    bool ingestSample(const hightorque_hw::ImuSample& sample, bool relayToMonitor);

private:
    void udpLoop();

    UdpReceiver udp_;
    std::thread udpThread_;
    std::atomic<bool> udpRunning_{false};
    std::atomic<bool>* externalQuit_{nullptr};
    hightorque_hw::YesenseImuDriver serial_;
    RelayCallback relayCb_;
    mutable std::mutex mutex_;
    ImuSnapshot latest_;
};

} // namespace pi_common
