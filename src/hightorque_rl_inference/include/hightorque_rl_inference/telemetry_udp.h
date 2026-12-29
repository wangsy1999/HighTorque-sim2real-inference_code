#ifndef HIGHTORQUE_RL_INFERENCE_TELEMETRY_UDP_H
#define HIGHTORQUE_RL_INFERENCE_TELEMETRY_UDP_H

#include "hightorque_rl_inference/hardware/power_bms.h"
#include "hightorque_rl_inference/hardware/yesense_imu.h"

#include <arpa/inet.h>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <netinet/in.h>
#include <poll.h>
#include <sstream>
#include <string>
#include <sys/socket.h>
#include <unistd.h>
#include <vector>

namespace hightorque_rl_inference
{

constexpr uint16_t kDefaultMonitorUdpPort = 19870;
constexpr uint16_t kDefaultCmdUdpPort     = 19871;
constexpr uint16_t kDefaultImuUdpPort     = 19872;
constexpr uint16_t kDefaultBusCtrlUdpPort = 19873;

/**
 * @brief Lightweight non-blocking loopback UDP sender for monitor JSON telemetry
 *        and internal IPC (zero external dependencies, replaces ROS topics).
 */
class UdpSender
{
public:
    UdpSender() = default;
    ~UdpSender() { close(); }

    UdpSender(const UdpSender&) = delete;
    UdpSender& operator=(const UdpSender&) = delete;

    bool init(const std::string& host, uint16_t port)
    {
        close();
        fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
        if (fd_ < 0)
        {
            return false;
        }
        std::memset(&addr_, 0, sizeof(addr_));
        addr_.sin_family = AF_INET;
        addr_.sin_port = htons(port);
        if (::inet_pton(AF_INET, host.c_str(), &addr_.sin_addr) != 1)
        {
            close();
            return false;
        }
        return true;
    }

    void close()
    {
        if (fd_ >= 0)
        {
            ::close(fd_);
            fd_ = -1;
        }
    }

    bool sendBytes(const void* data, size_t len) const
    {
        if (fd_ < 0 || !data || len == 0)
        {
            return false;
        }
        ssize_t n = ::sendto(fd_, data, len, MSG_DONTWAIT,
                             reinterpret_cast<const struct sockaddr*>(&addr_), sizeof(addr_));
        return n == static_cast<ssize_t>(len);
    }

    bool sendText(const std::string& text) const
    {
        return sendBytes(text.data(), text.size());
    }

private:
    int fd_{-1};
    struct sockaddr_in addr_{};
};

/**
 * @brief Lightweight non-blocking UDP receiver bound to localhost.
 */
class UdpReceiver
{
public:
    UdpReceiver() = default;
    ~UdpReceiver() { close(); }

    UdpReceiver(const UdpReceiver&) = delete;
    UdpReceiver& operator=(const UdpReceiver&) = delete;

    bool bind(uint16_t port, const std::string& host = "127.0.0.1")
    {
        close();
        fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
        if (fd_ < 0)
        {
            return false;
        }
        int opt = 1;
        ::setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

        struct sockaddr_in addr;
        std::memset(&addr, 0, sizeof(addr));
        addr.sin_family = AF_INET;
        addr.sin_port = htons(port);
        if (::inet_pton(AF_INET, host.c_str(), &addr.sin_addr) != 1)
        {
            close();
            return false;
        }
        if (::bind(fd_, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) != 0)
        {
            close();
            return false;
        }
        return true;
    }

    void close()
    {
        if (fd_ >= 0)
        {
            ::close(fd_);
            fd_ = -1;
        }
    }

    bool isOpen() const { return fd_ >= 0; }

    ssize_t recvFrom(void* buf, size_t maxLen, int timeoutMs, struct sockaddr_in* peerOut = nullptr) const
    {
        if (fd_ < 0 || !buf || maxLen == 0)
        {
            return -1;
        }
        if (timeoutMs >= 0)
        {
            struct pollfd pfd;
            pfd.fd = fd_;
            pfd.events = POLLIN;
            pfd.revents = 0;
            int ret = ::poll(&pfd, 1, timeoutMs);
            if (ret <= 0)
            {
                return ret;
            }
        }
        socklen_t peerLen = sizeof(struct sockaddr_in);
        return ::recvfrom(fd_, buf, maxLen, MSG_DONTWAIT,
                          reinterpret_cast<struct sockaddr*>(peerOut),
                          peerOut ? &peerLen : nullptr);
    }

    bool replyTo(const struct sockaddr_in& peer, const std::string& msg) const
    {
        if (fd_ < 0)
        {
            return false;
        }
        ssize_t n = ::sendto(fd_, msg.data(), msg.size(), MSG_DONTWAIT,
                             reinterpret_cast<const struct sockaddr*>(&peer), sizeof(peer));
        return n == static_cast<ssize_t>(msg.size());
    }

private:
    int fd_{-1};
};

/**
 * @brief Send a short request-reply UDP RPC to 127.0.0.1:port (e.g. bus acquire/release).
 */
inline bool udpRequestReply(uint16_t port,
                            const std::string& request,
                            std::string& replyOut,
                            int timeoutMs = 3000)
{
    int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0)
    {
        return false;
    }

    struct sockaddr_in addr;
    std::memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    ::inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);

    ssize_t sent = ::sendto(fd, request.data(), request.size(), 0,
                            reinterpret_cast<const struct sockaddr*>(&addr), sizeof(addr));
    if (sent != static_cast<ssize_t>(request.size()))
    {
        ::close(fd);
        return false;
    }

    struct pollfd pfd;
    pfd.fd = fd;
    pfd.events = POLLIN;
    pfd.revents = 0;
    int ret = ::poll(&pfd, 1, timeoutMs);
    if (ret <= 0)
    {
        ::close(fd);
        return false;
    }

    char buf[256];
    ssize_t n = ::recv(fd, buf, sizeof(buf) - 1, 0);
    ::close(fd);
    if (n <= 0)
    {
        return false;
    }
    buf[n] = '\0';
    replyOut.assign(buf, static_cast<size_t>(n));
    return true;
}

/**
 * @brief Compact binary packet for low-latency IMU loopback UDP broadcast (robot_base -> inference).
 */
#pragma pack(push, 1)
struct ImuUdpPacket
{
    uint32_t magic{0x494D5531}; // "IMU1"
    double timestampSec{0.0};
    double qw{1.0}, qx{0.0}, qy{0.0}, qz{0.0};
    double rollRad{0.0}, pitchRad{0.0}, yawRad{0.0};
    double gxRadS{0.0}, gyRadS{0.0}, gzRadS{0.0};
    double axMS2{0.0}, ayMS2{0.0}, azMS2{9.81};
};
#pragma pack(pop)

/**
 * @brief JSON telemetry publisher for the standalone read-only web joint monitor (UDP).
 */
class MonitorTelemetryUdp
{
public:
    bool init(const std::string& host = "127.0.0.1", uint16_t port = kDefaultMonitorUdpPort)
    {
        return sender_.init(host, port);
    }

    void publishState(const std::vector<double>& q,
                      const std::vector<double>& dq,
                      const std::vector<double>& tau) const
    {
        std::ostringstream oss;
        oss << "{\"type\":\"state\",\"q\":";
        appendArray(oss, q);
        oss << ",\"dq\":";
        appendArray(oss, dq);
        oss << ",\"tau\":";
        appendArray(oss, tau);
        oss << "}";
        sender_.sendText(oss.str());
    }

    void publishTarget(const std::vector<double>& q, const std::string& stateName, bool dryRun) const
    {
        std::ostringstream oss;
        oss << "{\"type\":\"" << (dryRun ? "dry_target" : "target")
            << "\",\"state\":\"" << stateName << "\",\"q\":";
        appendArray(oss, q);
        oss << "}";
        sender_.sendText(oss.str());
    }

    void publishEnable(bool outputEnabled,
                       const std::string& stateName,
                       double vx,
                       double vy,
                       double dyaw) const
    {
        std::ostringstream oss;
        oss << "{\"type\":\"enable\",\"enabled\":" << (outputEnabled ? "true" : "false")
            << ",\"state\":\"" << stateName << "\",\"cmd_vel\":["
            << safeNum(vx) << "," << safeNum(vy) << "," << safeNum(dyaw) << "]}";
        sender_.sendText(oss.str());
    }

    void publishImu(const hightorque_hw::ImuSample& imu) const
    {
        std::ostringstream oss;
        oss << "{\"type\":\"imu\",\"quat\":["
            << safeNum(imu.qw) << "," << safeNum(imu.qx) << ","
            << safeNum(imu.qy) << "," << safeNum(imu.qz) << "],\"gyro\":["
            << safeNum(imu.gxRadS) << "," << safeNum(imu.gyRadS) << ","
            << safeNum(imu.gzRadS) << "],\"accel\":["
            << safeNum(imu.axMS2) << "," << safeNum(imu.ayMS2) << ","
            << safeNum(imu.azMS2) << "]}";
        sender_.sendText(oss.str());
    }

    void publishBattery(const hightorque_hw::PowerBmsState& bms) const
    {
        std::ostringstream oss;
        oss << "{\"type\":\"battery\",\"voltage\":" << safeNum(bms.voltageV)
            << ",\"current\":" << safeNum(bms.currentA)
            << ",\"temp\":" << safeNum(bms.temperatureC)
            << ",\"error\":" << static_cast<int>(bms.bmsError) << "}";
        sender_.sendText(oss.str());
    }

private:
    static double safeNum(double v)
    {
        return std::isfinite(v) ? v : 0.0;
    }

    static void appendArray(std::ostringstream& oss, const std::vector<double>& vals)
    {
        oss << "[";
        for (size_t i = 0; i < vals.size(); ++i)
        {
            if (i > 0) oss << ",";
            oss << safeNum(vals[i]);
        }
        oss << "]";
    }

    UdpSender sender_;
};

} // namespace hightorque_rl_inference

#endif // HIGHTORQUE_RL_INFERENCE_TELEMETRY_UDP_H
