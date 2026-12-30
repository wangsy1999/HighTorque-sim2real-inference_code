#pragma once

#include <cstddef>
#include <cstdint>
#include <netinet/in.h>
#include <string>

namespace pi_common
{

constexpr uint16_t kDefaultMonitorUdpPort = 19870;
constexpr uint16_t kDefaultCmdUdpPort     = 19871;
constexpr uint16_t kDefaultImuUdpPort     = 19872;
constexpr uint16_t kDefaultBusCtrlUdpPort = 19873;

class UdpSender
{
public:
    UdpSender() = default;
    ~UdpSender();

    UdpSender(const UdpSender&) = delete;
    UdpSender& operator=(const UdpSender&) = delete;

    bool init(const std::string& host, uint16_t port);
    void close();

    bool sendBytes(const void* data, size_t len) const;
    bool sendText(const std::string& text) const;

private:
    int fd_{-1};
    struct sockaddr_in addr_{};
};

class UdpReceiver
{
public:
    UdpReceiver() = default;
    ~UdpReceiver();

    UdpReceiver(const UdpReceiver&) = delete;
    UdpReceiver& operator=(const UdpReceiver&) = delete;

    bool bind(uint16_t port, const std::string& host = "127.0.0.1");
    void close();
    bool isOpen() const { return fd_ >= 0; }

    ssize_t recvFrom(void* buf, size_t maxLen, int timeoutMs, struct sockaddr_in* peerOut = nullptr) const;
    bool replyTo(const struct sockaddr_in& peer, const std::string& msg) const;

private:
    int fd_{-1};
};

bool udpRequestReply(uint16_t port,
                     const std::string& request,
                     std::string& replyOut,
                     int timeoutMs = 3000);

} // namespace pi_common
