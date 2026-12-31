// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#pragma once

#include "hightorque_hw/joystick_input.h"
#include "pi_common/keyboard.h"

#include <atomic>
#include <memory>
#include <string>
#include <vector>

namespace pi_common
{

enum class ControlAction
{
    None = 0, EnableReal, DisableReal, Reset, ToggleRun, EmergencyStop, SetVelocity,
};

struct ControlEvent
{
    ControlAction action{ControlAction::None};
    double vx{0.0}, vy{0.0}, dyaw{0.0};
};

struct VelocityLimits
{
    double xMin{0.0}, xMax{0.0}, yMin{0.0}, yMax{0.0}, yawMin{0.0}, yawMax{0.0};
};

struct ControlInputConfig
{
    std::string joyDevice;
    VelocityLimits velLimits;
};

ControlEvent parseKeyboardKey(char key, bool isRunning, const double currentCmdVel[3]);
int runJoystickCheck(const std::string& devicePath, const std::atomic<bool>& quit);

class ControlInputHub
{
public:
    ~ControlInputHub() { stop(); }
    ControlInputHub() = default;
    ControlInputHub(const ControlInputHub&) = delete;
    ControlInputHub& operator=(const ControlInputHub&) = delete;

    void start(const ControlInputConfig& cfg);
    void activateKeyboard();
    void stop();

    bool isJoystickCentered() const;
    void pollEvents(bool isRunning, const double currentCmdVel[3], std::vector<ControlEvent>& out);
    char lastKey() const { return lastKey_; }

private:
    void pollJoystick(bool isRunning, std::vector<ControlEvent>& out);

    ControlInputConfig cfg_;
    std::unique_ptr<KeyboardInput> keyboard_;
    hightorque_hw::JoystickInput joystick_;
    bool prevStart_{false}, prevX_{false}, prevA_{false};
    char lastKey_{0};
    double lastJoySec_{0.0}, lastKeyVelSec_{0.0};
};

} // namespace pi_common
