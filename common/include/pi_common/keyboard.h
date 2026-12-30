// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#pragma once

#include <poll.h>
#include <termios.h>
#include <unistd.h>

namespace pi_common
{

class KeyboardInput
{
public:
    explicit KeyboardInput(int fd = STDIN_FILENO) : fd_(fd)
    {
        if (!::isatty(fd_)) return;
        if (::tcgetattr(fd_, &original_) != 0) return;
        termios settings = original_;
        settings.c_lflag &= ~(ICANON | ECHO);
        settings.c_cc[VMIN] = 0;
        settings.c_cc[VTIME] = 0;
        if (::tcsetattr(fd_, TCSANOW, &settings) != 0) return;
        restore_ = true;
    }

    KeyboardInput(const KeyboardInput&) = delete;
    KeyboardInput& operator=(const KeyboardInput&) = delete;

    ~KeyboardInput()
    {
        if (restore_) ::tcsetattr(fd_, TCSANOW, &original_);
    }

    char readKey() const
    {
        if (!restore_) return 0;
        pollfd input{fd_, POLLIN, 0};
        if (::poll(&input, 1, 0) <= 0) return 0;
        if (input.revents & (POLLERR | POLLNVAL)) return 0;
        char key = 0;
        return (::read(fd_, &key, 1) > 0) ? key : 0;
    }

private:
    int fd_;
    termios original_{};
    bool restore_{false};
};

} // namespace pi_common
