// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#pragma once

#include "pi_common/sys_utils.h"

#include <array>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <functional>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

namespace pi_common
{

class PolicyTimeout : public std::runtime_error
{
public:
    using std::runtime_error::runtime_error;
};

/**
 * @brief Asynchronous mailbox-pattern policy inference worker (modeled on g1_deploy::PolicyWorker).
 */
template <class Observation, class Target>
class PolicyWorker
{
public:
    using Clock = std::chrono::steady_clock;
    using Velocity = std::array<double, 3>;

    struct Result
    {
        Target target;
        Clock::time_point inputAt;
        Clock::time_point completedAt;
        double inferMs{0.0};
    };

    using StepFn = std::function<Target(const Observation&, const Velocity&)>;
    using ResetFn = std::function<void()>;
    using OnTargetFn = std::function<void(const Target&)>;

    PolicyWorker(StepFn stepFn,
                 ResetFn resetFn,
                 Clock::duration updatePeriod = std::chrono::milliseconds(20),
                 OnTargetFn onTargetFn = nullptr,
                 int rtPriority = 0,
                 const char* threadName = nullptr)
        : step_(std::move(stepFn)),
          reset_(std::move(resetFn)),
          onTarget_(std::move(onTargetFn)),
          period_(validPeriod(updatePeriod)),
          targetTimeout_(3 * period_),
          rtPriority_(rtPriority),
          threadName_(threadName),
          thread_([this] { run(); })
    {
    }

    ~PolicyWorker()
    {
        {
            std::lock_guard<std::mutex> lk(mutex_);
            closed_ = true;
        }
        changed_.notify_all();
        if (thread_.joinable()) thread_.join();
    }

    PolicyWorker(const PolicyWorker&) = delete;
    PolicyWorker& operator=(const PolicyWorker&) = delete;

    void begin(bool strict)
    {
        std::lock_guard<std::mutex> lk(mutex_);
        ++activationId_;
        active_ = true;
        haveInput_ = false;
        enforceDeadline_ = strict;
        result_.reset();
        error_ = nullptr;
        startedAt_ = Clock::now();
        changed_.notify_all();
    }

    void pause()
    {
        std::lock_guard<std::mutex> lk(mutex_);
        ++activationId_;
        active_ = false;
        haveInput_ = false;
        result_.reset();
        error_ = nullptr;
        changed_.notify_all();
    }

    void submit(const Observation& obs, const Velocity& velocity)
    {
        std::lock_guard<std::mutex> lk(mutex_);
        if (!active_) return;
        observation_ = obs;
        velocity_ = velocity;
        submittedAt_ = Clock::now();
        haveInput_ = true;
        changed_.notify_all();
    }

    std::optional<Result> latest()
    {
        std::lock_guard<std::mutex> lk(mutex_);
        if (error_) std::rethrow_exception(error_);
        if (!active_) return std::nullopt;

        const auto now = Clock::now();
        const bool timedOut = result_
                                  ? ((now - result_->completedAt) >= targetTimeout_ ||
                                     (now - result_->inputAt) >= targetTimeout_)
                                  : ((now - startedAt_) >= targetTimeout_);
        if (timedOut) throw PolicyTimeout("Policy target stale (three-period watchdog)");
        return result_;
    }

private:
    static Clock::duration validPeriod(Clock::duration value)
    {
        if (value < std::chrono::milliseconds(2))
        {
            throw std::invalid_argument("PolicyWorker period must be >= 2 ms");
        }
        return value;
    }

    void run()
    {
        if (rtPriority_ > 0)
        {
            std::string rtNote;
            if (!setCurrentThreadRealtime(rtPriority_, threadName_, &rtNote))
                std::fprintf(stderr, "[WARN] %s\n", rtNote.c_str());
        }
        std::unique_lock<std::mutex> lk(mutex_);
        uint64_t resetActivationId = 0;
        Clock::time_point nextDeadline{};

        while (!closed_)
        {
            changed_.wait(lk, [&] {
                return closed_ || (active_ && haveInput_ && !error_);
            });
            if (closed_) break;

            const uint64_t activationId = activationId_;
            if (resetActivationId != activationId)
            {
                resetActivationId = activationId;
                lk.unlock();
                try
                {
                    if (reset_) reset_();
                }
                catch (...)
                {
                    lk.lock();
                    if (activationId_ == activationId && active_) error_ = std::current_exception();
                    continue;
                }
                lk.lock();
                if (closed_ || !active_ || activationId_ != activationId) continue;
                nextDeadline = Clock::now();
            }

            if (Clock::now() < nextDeadline)
            {
                changed_.wait_until(lk, nextDeadline, [&] {
                    return closed_ || !active_ || activationId_ != activationId;
                });
                continue;
            }

            const auto obs = observation_;
            const auto vel = velocity_;
            const auto inputAt = submittedAt_;
            const bool enforceDeadline = enforceDeadline_;
            lk.unlock();

            try
            {
                const auto started = Clock::now();
                if ((started - inputAt) >= targetTimeout_)
                {
                    throw PolicyTimeout("Policy input snapshot stale");
                }
                Target target = step_(obs, vel);
                const auto completed = Clock::now();
                if (enforceDeadline && (completed - started) > period_)
                {
                    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(period_).count();
                    throw std::runtime_error("Policy inference exceeded " + std::to_string(ms) + " ms period");
                }
                const double inferMs = std::chrono::duration<double, std::milli>(completed - started).count();
                lk.lock();
                if (activationId_ == activationId && active_ && !closed_)
                {
                    result_ = Result{std::move(target), inputAt, completed, inferMs};
                    if (onTarget_) onTarget_(result_->target);
                }
            }
            catch (...)
            {
                lk.lock();
                if (activationId_ == activationId && active_ && !closed_)
                {
                    error_ = std::current_exception();
                }
            }

            nextDeadline += period_;
            const auto now = Clock::now();
            if (nextDeadline <= now)
            {
                nextDeadline += period_ * ((now - nextDeadline) / period_ + 1);
            }
        }
    }

    StepFn step_;
    ResetFn reset_;
    OnTargetFn onTarget_;
    const Clock::duration period_;
    const Clock::duration targetTimeout_;
    int rtPriority_{0};
    const char* threadName_{nullptr};

    std::mutex mutex_;
    std::condition_variable changed_;
    bool closed_{false};
    bool active_{false};
    bool haveInput_{false};
    bool enforceDeadline_{false};
    uint64_t activationId_{0};
    Observation observation_{};
    Velocity velocity_{};
    Clock::time_point submittedAt_{};
    Clock::time_point startedAt_{};
    std::optional<Result> result_;
    std::exception_ptr error_;
    std::thread thread_;
};

} // namespace pi_common
