// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#ifndef HIGHTORQUE_RL_INFERENCE_HARDWARE_JOYSTICK_INPUT_H
#define HIGHTORQUE_RL_INFERENCE_HARDWARE_JOYSTICK_INPUT_H

#include <atomic>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace hightorque_hw
{

struct JoystickState
{
    std::vector<float> axes;
    std::vector<int> buttons;
    bool connected{false};
};

/**
 * @brief Native Linux /dev/input/js* joystick reader (replaces ROS joy_node).
 *        Normalizes axes with the same sign convention as ROS joy_node (-value / 32767.0f)
 *        and supports automatic hot-plug / reconnect.
 */
class JoystickInput
{
public:
    JoystickInput() = default;
    ~JoystickInput();

    JoystickInput(const JoystickInput&) = delete;
    JoystickInput& operator=(const JoystickInput&) = delete;

    void start(const std::string& device = "/dev/input/js0");
    void stop();

    bool getState(JoystickState& out) const;

private:
    void readLoop();

    std::string device_{"/dev/input/js0"};
    std::atomic<bool> running_{false};
    std::thread thread_;

    mutable std::mutex mutex_;
    JoystickState state_;
};

} // namespace hightorque_hw

#endif // HIGHTORQUE_RL_INFERENCE_HARDWARE_JOYSTICK_INPUT_H
