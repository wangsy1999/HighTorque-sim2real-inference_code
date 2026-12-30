// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#include "hightorque_hw/oled_display.h"

#include <arpa/inet.h>
#include <cstdio>
#include <cstring>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

namespace hightorque_hw
{

namespace
{

std::vector<uint8_t> wrapOledPacket(uint8_t cmd, const uint8_t* payload, size_t payloadLen)
{
    std::vector<uint8_t> pkt;
    pkt.reserve(payloadLen + 7);
    pkt.push_back(0xA5);
    pkt.push_back(0x5A);
    pkt.push_back(static_cast<uint8_t>(payloadLen + 1)); // matches upstream: cmd + payload
    pkt.push_back(cmd);
    if (payload && payloadLen > 0)
    {
        pkt.insert(pkt.end(), payload, payload + payloadLen);
    }
    pkt.push_back(0x66);
    pkt.push_back(0x47);
    pkt.push_back(0x74);
    return pkt;
}

} // namespace

bool OledDisplay::open(const std::string& device,
                       int can1Num,
                       int can2Num,
                       int can3Num,
                       int can4Num,
                       std::string* errOut)
{
    std::lock_guard<std::mutex> lk(writeMutex_);
    can1Num_ = can1Num;
    can2Num_ = can2Num;
    can3Num_ = can3Num;
    can4Num_ = can4Num;
    if (!serial_.open(device, 115200, errOut))
    {
        return false;
    }
    std::printf("[oled_display] Opened %s @ 115200 baud (CAN motors: %d/%d/%d/%d)\n",
                device.c_str(), can1Num_, can2Num_, can3Num_, can4Num_);
    return true;
}

void OledDisplay::close()
{
    std::lock_guard<std::mutex> lk(writeMutex_);
    serial_.close();
}

bool OledDisplay::writePacket(const std::vector<uint8_t>& pkt)
{
    std::lock_guard<std::mutex> lk(writeMutex_);
    if (!serial_.isOpen())
    {
        return false;
    }
    return serial_.writeAll(pkt.data(), pkt.size());
}

std::vector<uint8_t> OledDisplay::buildImuFrame(bool imuOnline, const float rpy[3])
{
    uint8_t payload[13];
    payload[0] = imuOnline ? 1 : 0;
    std::memcpy(payload + 1, rpy, 12);
    return wrapOledPacket(0x10, payload, sizeof(payload));
}

std::vector<uint8_t> OledDisplay::buildBatteryFrame(float volt)
{
    uint8_t payload[4];
    std::memcpy(payload, &volt, 4);
    return wrapOledPacket(0x13, payload, sizeof(payload));
}

std::vector<uint8_t> OledDisplay::buildFsmFrame(int32_t fsmState)
{
    uint8_t payload[4];
    std::memcpy(payload, &fsmState, 4);
    return wrapOledPacket(0x14, payload, sizeof(payload));
}

std::array<uint32_t, 3> OledDisplay::queryLocalIpv4()
{
    std::array<uint32_t, 3> ips = {0, 0, 0};
    static const char* kAdapters[3] = {"lo", "eth0", "wlan0"};
    int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0)
    {
        return ips;
    }
    for (int i = 0; i < 3; ++i)
    {
        struct ifreq ifr;
        std::memset(&ifr, 0, sizeof(ifr));
        ifr.ifr_addr.sa_family = AF_INET;
        std::strncpy(ifr.ifr_name, kAdapters[i], IFNAMSIZ - 1);
        if (::ioctl(fd, SIOCGIFADDR, &ifr) == 0)
        {
            ips[static_cast<size_t>(i)] =
                reinterpret_cast<struct sockaddr_in*>(&ifr.ifr_addr)->sin_addr.s_addr;
        }
    }
    ::close(fd);
    return ips;
}

bool OledDisplay::sendImuStatus(bool imuOnline, const float rpy[3])
{
    return writePacket(buildImuFrame(imuOnline, rpy));
}

bool OledDisplay::sendMotorStatus(const uint8_t* statusArray, size_t count)
{
    const size_t total = static_cast<size_t>(can1Num_ + can2Num_ + can3Num_ + can4Num_);
    std::vector<uint8_t> payload(2 + total, 0);
    payload[0] = static_cast<uint8_t>((can1Num_ & 0x0F) | ((can2Num_ & 0x0F) << 4));
    payload[1] = static_cast<uint8_t>((can3Num_ & 0x0F) | ((can4Num_ & 0x0F) << 4));
    const size_t copyN = std::min(count, total);
    if (statusArray && copyN > 0)
    {
        std::memcpy(payload.data() + 2, statusArray, copyN);
    }
    return writePacket(wrapOledPacket(0x11, payload.data(), payload.size()));
}

bool OledDisplay::sendIpAddresses()
{
    const auto ips = queryLocalIpv4();
    return writePacket(wrapOledPacket(0x12, reinterpret_cast<const uint8_t*>(ips.data()), 12));
}

bool OledDisplay::sendBatteryVolt(float volt)
{
    return writePacket(buildBatteryFrame(volt));
}

bool OledDisplay::sendFsmState(int32_t fsmState)
{
    return writePacket(buildFsmFrame(fsmState));
}

} // namespace hightorque_hw
