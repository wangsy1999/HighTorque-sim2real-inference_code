// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#include "pi_common/udp_transport.h"

#include <arpa/inet.h>
#include <cstring>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

namespace pi_common
{

UdpSender::~UdpSender() { close(); }

bool UdpSender::init(const std::string& host, uint16_t port)
{
    close();
    fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd_ < 0) return false;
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

void UdpSender::close()
{
    if (fd_ >= 0)
    {
        ::close(fd_);
        fd_ = -1;
    }
}

bool UdpSender::sendBytes(const void* data, size_t len) const
{
    if (fd_ < 0 || !data || len == 0) return false;
    const ssize_t n = ::sendto(fd_, data, len, MSG_DONTWAIT,
                               reinterpret_cast<const struct sockaddr*>(&addr_), sizeof(addr_));
    return n == static_cast<ssize_t>(len);
}

bool UdpSender::sendText(const std::string& text) const
{
    return sendBytes(text.data(), text.size());
}

UdpReceiver::~UdpReceiver() { close(); }

bool UdpReceiver::bind(uint16_t port, const std::string& host)
{
    close();
    fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd_ < 0) return false;

    int opt = 1;
    ::setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    struct sockaddr_in addr{};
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

void UdpReceiver::close()
{
    if (fd_ >= 0)
    {
        ::close(fd_);
        fd_ = -1;
    }
}

ssize_t UdpReceiver::recvFrom(void* buf, size_t maxLen, int timeoutMs, struct sockaddr_in* peerOut) const
{
    if (fd_ < 0 || !buf || maxLen == 0) return -1;
    if (timeoutMs >= 0)
    {
        struct pollfd pfd{fd_, POLLIN, 0};
        const int ret = ::poll(&pfd, 1, timeoutMs);
        if (ret <= 0) return ret;
    }
    socklen_t peerLen = sizeof(struct sockaddr_in);
    return ::recvfrom(fd_, buf, maxLen, MSG_DONTWAIT,
                      reinterpret_cast<struct sockaddr*>(peerOut),
                      peerOut ? &peerLen : nullptr);
}

bool UdpReceiver::replyTo(const struct sockaddr_in& peer, const std::string& msg) const
{
    if (fd_ < 0) return false;
    const ssize_t n = ::sendto(fd_, msg.data(), msg.size(), MSG_DONTWAIT,
                               reinterpret_cast<const struct sockaddr*>(&peer), sizeof(peer));
    return n == static_cast<ssize_t>(msg.size());
}

bool udpRequestReply(uint16_t port,
                     const std::string& request,
                     std::string& replyOut,
                     int timeoutMs)
{
    const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) return false;

    struct sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    ::inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);

    const ssize_t sent = ::sendto(fd, request.data(), request.size(), 0,
                                  reinterpret_cast<const struct sockaddr*>(&addr), sizeof(addr));
    if (sent != static_cast<ssize_t>(request.size()))
    {
        ::close(fd);
        return false;
    }

    struct pollfd pfd{fd, POLLIN, 0};
    if (::poll(&pfd, 1, timeoutMs) <= 0)
    {
        ::close(fd);
        return false;
    }

    char buf[256];
    const ssize_t n = ::recv(fd, buf, sizeof(buf) - 1, 0);
    ::close(fd);
    if (n <= 0) return false;
    buf[n] = '\0';
    replyOut.assign(buf, static_cast<size_t>(n));
    return true;
}

} // namespace pi_common
