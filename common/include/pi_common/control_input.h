#pragma once

#include "hightorque_hw/joystick_input.h"
#include "pi_common/keyboard.h"
#include "pi_common/udp_transport.h"

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace pi_common
{

enum class ControlAction
{
    None = 0, EnableReal, DisableReal, Reset, ToggleRun, Run, Standby, EmergencyStop, Quit, SetVelocity,
};

struct ControlEvent
{
    ControlAction action{ControlAction::None};
    double vx{0.0}, vy{0.0}, dyaw{0.0};
    std::string source;
};

struct VelocityLimits
{
    double xMin{-0.30}, xMax{0.60}, yMin{-0.30}, yMax{0.30}, yawMin{-0.50}, yawMax{0.50};
};

struct ControlInputConfig
{
    bool enableKeyboard{true}, enableJoystick{true}, joyVelEnable{true};
    std::string joyDevice{"/dev/input/js0"};
    uint16_t cmdUdpPort{kDefaultCmdUdpPort};
    VelocityLimits velLimits;
    int joyBtnA{0}, joyBtnX{2}, joyBtnBack{6}, joyBtnStart{7};
    int joyVelXAxis{1}, joyVelYAxis{0}, joyVelYawAxis{3};
};

ControlEvent parseKeyboardKey(char key, bool isRunning, const double currentCmdVel[3]);
ControlEvent parseTextCommand(const std::string& rawCmd, std::string* unknownCmdOut = nullptr);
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
    void deactivateKeyboard();
    void stop();

    bool isKeyboardActive() const { return keyboard_ && keyboard_->isActive(); }
    bool isJoystickCentered() const;
    uint16_t cmdUdpPort() const { return cfg_.cmdUdpPort; }

    void pollEvents(bool isRunning, const double currentCmdVel[3], std::vector<ControlEvent>& out);

private:
    void pollJoystick(bool isRunning, std::vector<ControlEvent>& out);

    ControlInputConfig cfg_;
    std::unique_ptr<KeyboardInput> keyboard_;
    hightorque_hw::JoystickInput joystick_;
    UdpReceiver cmdUdp_;
    bool prevStart_{false}, prevX_{false}, prevA_{false};
    double lastJoySec_{0.0}, lastExtVelSec_{0.0};
};

} // namespace pi_common
