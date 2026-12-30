#pragma once

#include <chrono>
#include <stdexcept>
#include <thread>

namespace pi_common
{

template <class Clock = std::chrono::steady_clock>
class LoopScheduler
{
public:
    using Duration = typename Clock::duration;
    using TimePoint = typename Clock::time_point;

    explicit LoopScheduler(Duration period, TimePoint start = Clock::now())
        : period_(period), next_(start)
    {
        if (period_ <= Duration::zero())
        {
            throw std::invalid_argument("LoopScheduler period must be positive");
        }
    }

    static LoopScheduler fromHz(double hz, TimePoint start = Clock::now())
    {
        if (hz <= 0.0)
        {
            throw std::invalid_argument("LoopScheduler frequency must be positive");
        }
        const auto dur = std::chrono::duration_cast<Duration>(std::chrono::duration<double>(1.0 / hz));
        return LoopScheduler(dur > Duration::zero() ? dur : Duration(1), start);
    }

    TimePoint advance(TimePoint now)
    {
        next_ += period_;
        if (next_ <= now)
        {
            next_ += period_ * ((now - next_) / period_ + 1);
        }
        return next_;
    }

    void sleep()
    {
        std::this_thread::sleep_until(advance(Clock::now()));
    }

    Duration period() const { return period_; }

private:
    Duration period_;
    TimePoint next_;
};

} // namespace pi_common
