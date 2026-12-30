// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#pragma once

#include <atomic>
#include <cerrno>
#include <chrono>
#include <deque>
#include <fcntl.h>
#include <iostream>
#include <mutex>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <sstream>
#include <string>
#include <thread>
#include <unistd.h>

namespace pi_common
{

/**
 * @brief Non-blocking best-effort async logger (modeled on g1_deploy::AsyncLog).
 *        Uses a bounded queue and try-lock producer so control loops never block on stdout.
 */
class AsyncLog
{
public:
    class Entry : public std::ostringstream
    {
    public:
        explicit Entry(AsyncLog& log) : log_(log) {}
        ~Entry() noexcept
        {
            try
            {
                log_.submit(str());
            }
            catch (...)
            {
            }
        }

    private:
        AsyncLog& log_;
    };

    explicit AsyncLog(int outputFd = STDOUT_FILENO)
        : fd_(openNonBlocking(outputFd)),
          thread_([this] { run(); })
    {
    }

    ~AsyncLog()
    {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(20);
        while (std::chrono::steady_clock::now() < deadline)
        {
            {
                std::lock_guard<std::mutex> lk(mutex_);
                if (pending_.empty() && !writing_) break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        closed_.store(true);
        if (thread_.joinable()) thread_.join();
        if (fd_ >= 0) ::close(fd_);
    }

    AsyncLog(const AsyncLog&) = delete;
    AsyncLog& operator=(const AsyncLog&) = delete;

    Entry line() { return Entry(*this); }

private:
    static int openNonBlocking(int outputFd)
    {
        if (outputFd == STDOUT_FILENO) std::cout.flush();
        return ::open(("/proc/self/fd/" + std::to_string(outputFd)).c_str(),
                      O_WRONLY | O_NONBLOCK | O_APPEND | O_CLOEXEC);
    }

    void submit(std::string message) noexcept
    {
        try
        {
            std::unique_lock<std::mutex> lk(mutex_, std::try_to_lock);
            if (lk && pending_.size() < 64)
            {
                pending_.push_back(std::move(message));
            }
        }
        catch (...)
        {
        }
    }

    void run()
    {
        sigset_t signals;
        sigemptyset(&signals);
        sigaddset(&signals, SIGPIPE);
        pthread_sigmask(SIG_BLOCK, &signals, nullptr);

        while (!closed_.load())
        {
            std::string message;
            {
                std::lock_guard<std::mutex> lk(mutex_);
                if (!pending_.empty())
                {
                    writing_ = true;
                    message = std::move(pending_.front());
                    pending_.pop_front();
                }
            }
            if (message.empty())
            {
                writing_ = false;
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
                continue;
            }
            size_t offset = 0;
            while (fd_ >= 0 && offset < message.size() && !closed_.load())
            {
                pollfd out{fd_, POLLOUT, 0};
                if (::poll(&out, 1, 10) <= 0) continue;
                if (out.revents & (POLLERR | POLLHUP | POLLNVAL)) break;
                const ssize_t n = ::write(fd_, message.data() + offset, message.size() - offset);
                if (n > 0) offset += static_cast<size_t>(n);
                else if (n < 0 && (errno == EINTR || errno == EAGAIN)) continue;
                else break;
            }
            writing_ = false;
        }
    }

    std::mutex mutex_;
    std::deque<std::string> pending_;
    std::atomic<bool> closed_{false};
    std::atomic<bool> writing_{false};
    int fd_{-1};
    std::thread thread_;
};

} // namespace pi_common
