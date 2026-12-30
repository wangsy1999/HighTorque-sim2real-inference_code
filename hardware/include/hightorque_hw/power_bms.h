// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#ifndef HIGHTORQUE_RL_INFERENCE_HARDWARE_POWER_BMS_H
#define HIGHTORQUE_RL_INFERENCE_HARDWARE_POWER_BMS_H

#include <atomic>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <thread>

namespace hightorque_hw
{

struct PowerBmsState
{
    float voltageV{0.0f};
    float currentA{0.0f};
    float temperatureC{0.0f};
    int8_t bmsError{0};
    uint8_t controlSwitch{0};
    uint8_t powerSwitch{0};
    bool valid{false};
};

/**
 * @brief Decode a single HighTorque BMS / power-switch CAN frame into PowerBmsState.
 *        Matches livelybot_power/src/power_class.cpp protocol.
 */
bool decodePowerCanFrame(uint32_t canId, const uint8_t* data, uint8_t dlc, PowerBmsState& state);

/**
 * @brief Native ROS-free SocketCAN BMS reader (replaces livelybot_power/power_node).
 */
class PowerBmsDriver
{
public:
    using Callback = std::function<void(const PowerBmsState&)>;

    PowerBmsDriver() = default;
    ~PowerBmsDriver();

    PowerBmsDriver(const PowerBmsDriver&) = delete;
    PowerBmsDriver& operator=(const PowerBmsDriver&) = delete;

    bool start(const std::string& canInterface = "can0",
               Callback onUpdate = nullptr,
               std::string* errOut = nullptr);
    void stop();

    bool getLatest(PowerBmsState& out) const;

private:
    void recvLoop();

    int sockFd_{-1};
    std::atomic<bool> running_{false};
    std::thread thread_;
    Callback callback_;

    mutable std::mutex mutex_;
    PowerBmsState state_;
};

} // namespace hightorque_hw

#endif // HIGHTORQUE_RL_INFERENCE_HARDWARE_POWER_BMS_H
