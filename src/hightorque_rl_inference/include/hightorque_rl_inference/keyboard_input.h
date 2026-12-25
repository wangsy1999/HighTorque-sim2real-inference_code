#ifndef HIGHTORQUE_RL_INFERENCE_KEYBOARD_INPUT_H
#define HIGHTORQUE_RL_INFERENCE_KEYBOARD_INPUT_H

#include <cerrno>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

namespace hightorque_rl_inference
{

/**
 * @brief Non-blocking single-key terminal reader (TTY-safe for roslaunch/rosrun)
 *        非阻塞单键终端读取器（兼容 roslaunch 非 TTY 环境，退出时自动恢复终端配置）
 */
class KeyboardInput
{
public:
    explicit KeyboardInput(int fd = STDIN_FILENO) : fd_(fd)
    {
        if (!isatty(fd_))
        {
            return;
        }
        if (tcgetattr(fd_, &original_) != 0)
        {
            return;
        }
        termios settings = original_;
        settings.c_lflag &= ~(ICANON | ECHO);
        settings.c_cc[VMIN] = 0;
        settings.c_cc[VTIME] = 0;
        if (tcsetattr(fd_, TCSANOW, &settings) != 0)
        {
            return;
        }
        restore_ = true;
    }

    KeyboardInput(const KeyboardInput&) = delete;
    KeyboardInput& operator=(const KeyboardInput&) = delete;

    ~KeyboardInput()
    {
        if (restore_)
        {
            tcsetattr(fd_, TCSANOW, &original_);
        }
    }

    bool isActive() const
    {
        return restore_;
    }

    char readKey() const
    {
        if (!restore_)
        {
            return 0;
        }
        pollfd input{fd_, POLLIN, 0};
        const int ready = poll(&input, 1, 0);
        if (ready <= 0)
        {
            return 0;
        }
        if (input.revents & (POLLERR | POLLNVAL))
        {
            return 0;
        }
        char key = 0;
        const ssize_t count = read(fd_, &key, 1);
        if (count <= 0)
        {
            return 0;
        }
        return key;
    }

private:
    int fd_;
    termios original_{};
    bool restore_{false};
};

} // namespace hightorque_rl_inference

#endif // HIGHTORQUE_RL_INFERENCE_KEYBOARD_INPUT_H
