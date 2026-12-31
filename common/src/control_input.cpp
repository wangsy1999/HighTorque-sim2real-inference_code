// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#include "pi_common/control_input.h"
#include "pi_common/sys_utils.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <thread>

namespace pi_common
{

namespace
{
constexpr int kJoyBtnA = 0;
constexpr int kJoyBtnX = 2;
constexpr int kJoyBtnBack = 6;
constexpr int kJoyBtnStart = 7;
constexpr int kJoyVelXAxis = 1;
constexpr int kJoyVelYAxis = 0;
constexpr int kJoyVelYawAxis = 3;
} // namespace

ControlEvent parseKeyboardKey(char key, bool isRunning, const double cur[3])
{
    ControlEvent ev{ControlAction::None, 0, 0, 0};
    if (key == 0) return ev;
    if (key == ' ')               { ev.action = ControlAction::EmergencyStop; return ev; }
    if (key == '9')               { ev.action = ControlAction::EnableReal; return ev; }
    if (key == '0')               { ev.action = ControlAction::DisableReal; return ev; }
    if (key == 'p' || key == 'P') { ev.action = ControlAction::Reset; return ev; }
    if (key == 'r' || key == 'R') { ev.action = ControlAction::ToggleRun; return ev; }
    if (!isRunning || !cur) return ev;

    ev.vx = cur[0]; ev.vy = cur[1]; ev.dyaw = cur[2];
    switch (key)
    {
        case 'w': case 'W': ev.vx += 0.1;   ev.action = ControlAction::SetVelocity; break;
        case 's': case 'S': ev.vx -= 0.1;   ev.action = ControlAction::SetVelocity; break;
        case 'a': case 'A': ev.vy += 0.1;   ev.action = ControlAction::SetVelocity; break;
        case 'd': case 'D': ev.vy -= 0.1;   ev.action = ControlAction::SetVelocity; break;
        case 'q': case 'Q': ev.dyaw += 0.1; ev.action = ControlAction::SetVelocity; break;
        case 'e': case 'E': ev.dyaw -= 0.1; ev.action = ControlAction::SetVelocity; break;
        case 'x': case 'X': ev.vx = ev.vy = ev.dyaw = 0; ev.action = ControlAction::SetVelocity; break;
        default: break;
    }
    return ev;
}

void ControlInputHub::start(const ControlInputConfig& cfg)
{
    stop();
    cfg_ = cfg;
    prevStart_ = prevX_ = prevA_ = false;
    lastJoySec_ = lastKeyVelSec_ = 0.0;
    if (!cfg_.joyDevice.empty()) joystick_.start(cfg_.joyDevice);
}

void ControlInputHub::activateKeyboard()
{
    if (!keyboard_) keyboard_ = std::make_unique<KeyboardInput>();
}

void ControlInputHub::stop()
{
    keyboard_.reset();
    joystick_.stop();
}

bool ControlInputHub::isJoystickCentered() const
{
    hightorque_hw::JoystickState joy;
    if (!joystick_.getState(joy)) return true;
    auto busy = [&](int idx) {
        return idx < static_cast<int>(joy.axes.size()) &&
               std::abs(joy.axes[static_cast<size_t>(idx)]) >= 0.12;
    };
    return !busy(kJoyVelXAxis) && !busy(kJoyVelYAxis) && !busy(kJoyVelYawAxis);
}

int runJoystickCheck(const std::string& devicePath, const std::atomic<bool>& quit)
{
    hightorque_hw::JoystickInput js;
    js.start(devicePath);
    std::printf("[check-joystick] Listening on %s (Ctrl+C to exit)...\n", devicePath.c_str());
    std::fflush(stdout);
    while (!quit.load())
    {
        hightorque_hw::JoystickState st;
        if (js.getState(st))
        {
            std::printf("\raxes:");
            for (size_t i = 0; i < st.axes.size() && i < 6; ++i) std::printf(" [%zu]=%+.2f", i, st.axes[i]);
            std::printf(" | btns:");
            for (size_t i = 0; i < st.buttons.size() && i < 12; ++i) if (st.buttons[i]) std::printf(" %zu", i);
            std::printf("      ");
            std::fflush(stdout);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    std::printf("\n");
    js.stop();
    return 0;
}

void ControlInputHub::pollEvents(bool isRunning, const double cur[3], std::vector<ControlEvent>& out)
{
    out.clear();
    lastKey_ = 0;
    if (keyboard_)
    {
        if (const char key = keyboard_->readKey(); key != 0)
        {
            lastKey_ = key;
            auto ev = parseKeyboardKey(key, isRunning, cur);
            if (ev.action != ControlAction::None)
            {
                if (ev.action == ControlAction::SetVelocity) lastKeyVelSec_ = monotonicNowSec();
                out.push_back(ev);
            }
        }
    }
    pollJoystick(isRunning, out);
}

void ControlInputHub::pollJoystick(bool isRunning, std::vector<ControlEvent>& out)
{
    hightorque_hw::JoystickState joy;
    if (!joystick_.getState(joy)) return;

    auto btn = [&](int idx) {
        return idx < static_cast<int>(joy.buttons.size()) && joy.buttons[static_cast<size_t>(idx)] == 1;
    };
    if (btn(kJoyBtnBack)) { out.push_back({ControlAction::EmergencyStop, 0, 0, 0}); return; }

    const bool s = btn(kJoyBtnStart), x = btn(kJoyBtnX), a = btn(kJoyBtnA);
    const bool sRise = s && !prevStart_, xRise = x && !prevX_, aRise = a && !prevA_;
    prevStart_ = s; prevX_ = x; prevA_ = a;

    const double now = monotonicNowSec();
    if (now - lastJoySec_ > 0.5)
    {
        if (sRise) { lastJoySec_ = now; out.push_back({ControlAction::EnableReal, 0, 0, 0}); return; }
        if (xRise) { lastJoySec_ = now; out.push_back({ControlAction::Reset, 0, 0, 0}); return; }
        if (aRise) { lastJoySec_ = now; out.push_back({ControlAction::ToggleRun, 0, 0, 0}); return; }
    }

    if (isRunning && (lastKeyVelSec_ <= 0.0 || now - lastKeyVelSec_ > 0.5))
    {
        auto axis = [&](int idx) {
            if (idx >= static_cast<int>(joy.axes.size())) return 0.0;
            const double v = joy.axes[static_cast<size_t>(idx)];
            return std::abs(v) < 0.08 ? 0.0 : v;
        };
        const double sx = axis(kJoyVelXAxis), sy = axis(kJoyVelYAxis), syaw = axis(kJoyVelYawAxis);
        const auto& l = cfg_.velLimits;
        out.push_back({ControlAction::SetVelocity,
                       sx >= 0 ? sx * l.xMax : -sx * l.xMin,
                       sy >= 0 ? sy * l.yMax : -sy * l.yMin,
                       syaw >= 0 ? syaw * l.yawMax : -syaw * l.yawMin});
    }
}

} // namespace pi_common
