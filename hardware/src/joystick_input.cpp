// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#include "hightorque_hw/joystick_input.h"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <fcntl.h>
#include <linux/joystick.h>
#include <poll.h>
#include <unistd.h>

namespace hightorque_hw
{

JoystickInput::~JoystickInput()
{
    stop();
}

void JoystickInput::start(const std::string& device)
{
    stop();
    device_ = device;
    running_.store(true);
    thread_ = std::thread(&JoystickInput::readLoop, this);
}

void JoystickInput::stop()
{
    running_.store(false);
    if (thread_.joinable())
    {
        thread_.join();
    }
}

bool JoystickInput::getState(JoystickState& out) const
{
    std::lock_guard<std::mutex> lk(mutex_);
    if (!state_.connected)
    {
        return false;
    }
    out = state_;
    return true;
}

void JoystickInput::readLoop()
{
    int fd = -1;
    bool loggedDisconnected = false;

    while (running_.load())
    {
        if (fd < 0)
        {
            fd = ::open(device_.c_str(), O_RDONLY | O_NONBLOCK);
            if (fd < 0)
            {
                if (!loggedDisconnected)
                {
                    std::printf("[joystick] Waiting for %s...\n", device_.c_str());
                    loggedDisconnected = true;
                }
                for (int i = 0; i < 20 && running_.load(); ++i)
                {
                    std::this_thread::sleep_for(std::chrono::milliseconds(50));
                }
                continue;
            }
            std::printf("[joystick] Connected: %s\n", device_.c_str());
            loggedDisconnected = false;
            {
                std::lock_guard<std::mutex> lk(mutex_);
                state_.axes.assign(8, 0.0f);
                state_.buttons.assign(16, 0);
                state_.connected = true;
            }
        }

        struct pollfd pfd;
        pfd.fd = fd;
        pfd.events = POLLIN;
        pfd.revents = 0;

        int ret = ::poll(&pfd, 1, 50);
        if (ret == 0)
        {
            continue;
        }
        if (ret < 0)
        {
            if (errno == EINTR)
            {
                continue;
            }
            ::close(fd);
            fd = -1;
            std::lock_guard<std::mutex> lk(mutex_);
            state_.connected = false;
            continue;
        }
        if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL))
        {
            std::printf("[joystick] Disconnected: %s\n", device_.c_str());
            ::close(fd);
            fd = -1;
            std::lock_guard<std::mutex> lk(mutex_);
            state_.connected = false;
            continue;
        }

        struct js_event ev;
        while (::read(fd, &ev, sizeof(ev)) == static_cast<ssize_t>(sizeof(ev)))
        {
            const uint8_t type = ev.type & ~JS_EVENT_INIT;
            std::lock_guard<std::mutex> lk(mutex_);
            if (type == JS_EVENT_BUTTON)
            {
                if (ev.number >= state_.buttons.size())
                {
                    state_.buttons.resize(ev.number + 1, 0);
                }
                state_.buttons[ev.number] = ev.value ? 1 : 0;
            }
            else if (type == JS_EVENT_AXIS)
            {
                if (ev.number >= state_.axes.size())
                {
                    state_.axes.resize(ev.number + 1, 0.0f);
                }
                // Match ROS joy_node sign convention: up/left = +1.0, down/right = -1.0
                float v = -static_cast<float>(ev.value) / 32767.0f;
                state_.axes[ev.number] = std::clamp(v, -1.0f, 1.0f);
            }
        }
    }

    if (fd >= 0)
    {
        ::close(fd);
    }
}

} // namespace hightorque_hw
