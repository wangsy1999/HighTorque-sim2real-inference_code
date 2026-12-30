// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#ifndef HIGHTORQUE_RL_INFERENCE_HARDWARE_OLED_DISPLAY_H
#define HIGHTORQUE_RL_INFERENCE_HARDWARE_OLED_DISPLAY_H

#include "hightorque_hw/serial_port.h"

#include <array>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

namespace hightorque_hw
{

/**
 * @brief Native ROS-free OLED UART display driver (replaces livelybot_oled).
 *        Frame format (0xA5 0x5A <len> <cmd> <payload...> 0x66 0x47 0x74)
 *        matches livelybot_oled/src/sensor_actuator_status.cpp byte-for-byte.
 */
class OledDisplay
{
public:
    OledDisplay() = default;
    ~OledDisplay() { close(); }

    OledDisplay(const OledDisplay&) = delete;
    OledDisplay& operator=(const OledDisplay&) = delete;

    bool open(const std::string& device = "/dev/ttyS4",
              int can1Num = 6,
              int can2Num = 6,
              int can3Num = 0,
              int can4Num = 0,
              std::string* errOut = nullptr);
    void close();
    bool isOpen() const { return serial_.isOpen(); }

    bool sendImuStatus(bool imuOnline, const float rpy[3]);
    bool sendMotorStatus(const uint8_t* statusArray, size_t count);
    bool sendIpAddresses();
    bool sendBatteryVolt(float volt);
    bool sendFsmState(int32_t fsmState);

    // Pure frame builders (exposed for unit testing)
    static std::vector<uint8_t> buildBatteryFrame(float volt);
    static std::vector<uint8_t> buildImuFrame(bool imuOnline, const float rpy[3]);
    static std::vector<uint8_t> buildFsmFrame(int32_t fsmState);
    static std::array<uint32_t, 3> queryLocalIpv4();

private:
    bool writePacket(const std::vector<uint8_t>& pkt);

    SerialPort serial_;
    mutable std::mutex writeMutex_;
    int can1Num_{6};
    int can2Num_{6};
    int can3Num_{0};
    int can4Num_{0};
};

} // namespace hightorque_hw

#endif // HIGHTORQUE_RL_INFERENCE_HARDWARE_OLED_DISPLAY_H
