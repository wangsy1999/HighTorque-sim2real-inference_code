#include "pi_common/control_input.h"
#include "pi_common/sys_utils.h"

#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <sstream>
#include <thread>

namespace pi_common
{

ControlEvent parseKeyboardKey(char key, bool isRunning, const double cur[3])
{
    ControlEvent ev{ControlAction::None, 0, 0, 0, "keyboard"};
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

ControlEvent parseTextCommand(const std::string& raw, std::string* unknownOut)
{
    ControlEvent ev{ControlAction::None, 0, 0, 0, "udp"};
    std::istringstream iss(raw);
    std::string head;
    if ((iss >> head) && (head == "vel" || head == "cmd_vel"))
    {
        if (iss >> ev.vx >> ev.vy >> ev.dyaw) { ev.action = ControlAction::SetVelocity; return ev; }
    }

    std::string cmd;
    for (unsigned char c : raw) if (!std::isspace(c)) cmd.push_back(static_cast<char>(std::tolower(c)));
    if (cmd.empty()) return ev;

    if (cmd == "enable" || cmd == "handover" || cmd == "real") ev.action = ControlAction::EnableReal;
    else if (cmd == "disable" || cmd == "dry_run" || cmd == "dry") ev.action = ControlAction::DisableReal;
    else if (cmd == "reset")   ev.action = ControlAction::Reset;
    else if (cmd == "toggle")  ev.action = ControlAction::ToggleRun;
    else if (cmd == "run")     ev.action = ControlAction::Run;
    else if (cmd == "standby") ev.action = ControlAction::Standby;
    else if (cmd == "stop" || cmd == "quit") ev.action = ControlAction::Quit;
    else if (unknownOut) *unknownOut = cmd;
    return ev;
}

void ControlInputHub::start(const ControlInputConfig& cfg)
{
    stop();
    cfg_ = cfg;
    prevStart_ = prevX_ = prevA_ = false;
    lastJoySec_ = lastExtVelSec_ = 0.0;
    if (!cmdUdp_.bind(cfg_.cmdUdpPort, "127.0.0.1"))
    {
        std::fprintf(stderr, "[WARN] Could not bind command UDP port %u\n", cfg_.cmdUdpPort);
    }
    if (cfg_.enableJoystick) joystick_.start(cfg_.joyDevice);
}

void ControlInputHub::activateKeyboard()
{
    if (cfg_.enableKeyboard && !keyboard_) keyboard_ = std::make_unique<KeyboardInput>();
}

void ControlInputHub::deactivateKeyboard() { keyboard_.reset(); }

void ControlInputHub::stop()
{
    keyboard_.reset();
    joystick_.stop();
    cmdUdp_.close();
}

bool ControlInputHub::isJoystickCentered() const
{
    if (!cfg_.enableJoystick) return true;
    hightorque_hw::JoystickState joy;
    if (!joystick_.getState(joy)) return true;
    auto busy = [&](int idx) {
        return idx >= 0 && idx < static_cast<int>(joy.axes.size()) &&
               std::abs(joy.axes[static_cast<size_t>(idx)]) >= 0.12;
    };
    return !busy(cfg_.joyVelXAxis) && !busy(cfg_.joyVelYAxis) && !busy(cfg_.joyVelYawAxis);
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
    if (keyboard_)
    {
        if (const char key = keyboard_->readKey(); key != 0)
        {
            auto ev = parseKeyboardKey(key, isRunning, cur);
            if (ev.action != ControlAction::None)
            {
                if (ev.action == ControlAction::SetVelocity) lastExtVelSec_ = monotonicNowSec();
                out.push_back(std::move(ev));
            }
        }
    }

    if (cmdUdp_.isOpen())
    {
        char buf[256];
        for (int i = 0; i < 8; ++i)
        {
            const ssize_t n = cmdUdp_.recvFrom(buf, sizeof(buf) - 1, 0);
            if (n <= 0) break;
            buf[n] = '\0';
            std::string unknown;
            auto ev = parseTextCommand(std::string(buf, static_cast<size_t>(n)), &unknown);
            if (ev.action != ControlAction::None)
            {
                if (ev.action == ControlAction::SetVelocity) lastExtVelSec_ = monotonicNowSec();
                out.push_back(std::move(ev));
            }
            else if (!unknown.empty())
            {
                std::fprintf(stderr, "[WARN] Unknown UDP command '%s'\n", unknown.c_str());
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
        return idx >= 0 && idx < static_cast<int>(joy.buttons.size()) && joy.buttons[static_cast<size_t>(idx)] == 1;
    };
    if (btn(cfg_.joyBtnBack)) { out.push_back({ControlAction::EmergencyStop, 0, 0, 0, "joystick"}); return; }

    const bool s = btn(cfg_.joyBtnStart), x = btn(cfg_.joyBtnX), a = btn(cfg_.joyBtnA);
    const bool sRise = s && !prevStart_, xRise = x && !prevX_, aRise = a && !prevA_;
    prevStart_ = s; prevX_ = x; prevA_ = a;

    const double now = monotonicNowSec();
    if (now - lastJoySec_ > 0.5)
    {
        if (sRise) { lastJoySec_ = now; out.push_back({ControlAction::EnableReal, 0, 0, 0, "joystick"}); return; }
        if (xRise) { lastJoySec_ = now; out.push_back({ControlAction::Reset, 0, 0, 0, "joystick"}); return; }
        if (aRise) { lastJoySec_ = now; out.push_back({ControlAction::ToggleRun, 0, 0, 0, "joystick"}); return; }
    }

    if (cfg_.joyVelEnable && isRunning && (lastExtVelSec_ <= 0.0 || now - lastExtVelSec_ > 0.5))
    {
        auto axis = [&](int idx) {
            if (idx < 0 || idx >= static_cast<int>(joy.axes.size())) return 0.0;
            const double v = joy.axes[static_cast<size_t>(idx)];
            return std::abs(v) < 0.08 ? 0.0 : v;
        };
        const double sx = axis(cfg_.joyVelXAxis), sy = axis(cfg_.joyVelYAxis), syaw = axis(cfg_.joyVelYawAxis);
        const auto& l = cfg_.velLimits;
        out.push_back({ControlAction::SetVelocity,
                       sx >= 0 ? sx * l.xMax : -sx * l.xMin,
                       sy >= 0 ? sy * l.yMax : -sy * l.yMin,
                       syaw >= 0 ? syaw * l.yawMax : -syaw * l.yawMin,
                       "joystick"});
    }
}

} // namespace pi_common
