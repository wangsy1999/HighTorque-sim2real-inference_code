// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#include "hightorque_hw/power_bms.h"

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

namespace hightorque_hw
{

namespace
{

constexpr uint8_t kBmsAddr = 0x06;
constexpr uint8_t kPowerSwitchAddr = 0x07;

int16_t readLeInt16(const uint8_t* buf, size_t offset)
{
    uint16_t u = static_cast<uint16_t>(buf[offset]) |
                 static_cast<uint16_t>(static_cast<uint16_t>(buf[offset + 1]) << 8);
    return static_cast<int16_t>(u);
}

} // namespace

bool decodePowerCanFrame(uint32_t canId, const uint8_t* data, uint8_t dlc, PowerBmsState& state)
{
    if (!data)
    {
        return false;
    }
    const uint8_t devAddr = static_cast<uint8_t>((canId >> 7) & 0xFF);
    const uint8_t dataType = static_cast<uint8_t>((canId >> 1) & 0x3F);
    const uint8_t appendFlag = static_cast<uint8_t>((canId >> 10) & 0xFF);

    if (appendFlag != 0)
    {
        return false;
    }
    if (devAddr == kBmsAddr && dataType == 0x01 && dlc >= 6)
    {
        state.voltageV = static_cast<float>(readLeInt16(data, 0)) / 100.0f;
        state.currentA = static_cast<float>(readLeInt16(data, 2)) / 100.0f;
        state.temperatureC = static_cast<float>(readLeInt16(data, 4)) / 100.0f;
        state.valid = true;
        return true;
    }
    if (devAddr == kBmsAddr && dataType == 0x02 && dlc >= 1)
    {
        state.bmsError = static_cast<int8_t>(data[0]);
        state.valid = true;
        return true;
    }
    if (devAddr == kPowerSwitchAddr && dataType == 0x02 && dlc >= 2)
    {
        state.controlSwitch = data[0];
        state.powerSwitch = data[1];
        state.valid = true;
        return true;
    }
    return false;
}

PowerBmsDriver::~PowerBmsDriver()
{
    stop();
}

bool PowerBmsDriver::start(const std::string& canInterface,
                           Callback onUpdate,
                           std::string* errOut)
{
    stop();

    int fd = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (fd < 0)
    {
        if (errOut) *errOut = std::string("socket(PF_CAN) failed: ") + std::strerror(errno);
        return false;
    }

    struct ifreq ifr;
    std::memset(&ifr, 0, sizeof(ifr));
    std::strncpy(ifr.ifr_name, canInterface.c_str(), IFNAMSIZ - 1);
    if (::ioctl(fd, SIOCGIFINDEX, &ifr) < 0)
    {
        if (errOut) *errOut = "ioctl(SIOCGIFINDEX, " + canInterface + ") failed: " + std::strerror(errno);
        ::close(fd);
        return false;
    }

    struct sockaddr_can addr;
    std::memset(&addr, 0, sizeof(addr));
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    if (::bind(fd, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) < 0)
    {
        if (errOut) *errOut = "bind(" + canInterface + ") failed: " + std::strerror(errno);
        ::close(fd);
        return false;
    }

    sockFd_ = fd;
    callback_ = std::move(onUpdate);
    running_.store(true);
    thread_ = std::thread(&PowerBmsDriver::recvLoop, this);
    std::printf("[power_bms] Listening on SocketCAN %s\n", canInterface.c_str());
    return true;
}

void PowerBmsDriver::stop()
{
    running_.store(false);
    if (thread_.joinable())
    {
        thread_.join();
    }
    if (sockFd_ >= 0)
    {
        ::close(sockFd_);
        sockFd_ = -1;
    }
}

bool PowerBmsDriver::getLatest(PowerBmsState& out) const
{
    std::lock_guard<std::mutex> lk(mutex_);
    if (!state_.valid)
    {
        return false;
    }
    out = state_;
    return true;
}

void PowerBmsDriver::recvLoop()
{
    struct can_frame frame;
    while (running_.load())
    {
        struct pollfd pfd;
        pfd.fd = sockFd_;
        pfd.events = POLLIN;
        pfd.revents = 0;

        int ret = ::poll(&pfd, 1, 50);
        if (ret <= 0)
        {
            continue;
        }
        ssize_t n = ::read(sockFd_, &frame, sizeof(frame));
        if (n != static_cast<ssize_t>(sizeof(frame)))
        {
            continue;
        }

        PowerBmsState snapshot;
        bool updated = false;
        {
            std::lock_guard<std::mutex> lk(mutex_);
            updated = decodePowerCanFrame(frame.can_id, frame.data, frame.can_dlc, state_);
            if (updated)
            {
                snapshot = state_;
            }
        }
        if (updated && callback_)
        {
            callback_(snapshot);
        }
    }
}

} // namespace hightorque_hw
