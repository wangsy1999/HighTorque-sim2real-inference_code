// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#pragma once

#include <deque>
#include <stdexcept>
#include <vector>

namespace pi_common
{

/**
 * @brief Push a new observation frame into a fixed-capacity history queue (oldest -> newest).
 *        Modeled on g1_deploy::PushHistory; optionally backfills the full window on first frame.
 */
template <class Frame>
void pushHistory(std::deque<Frame>& history,
                 const Frame& frame,
                 size_t capacity,
                 bool& initialized,
                 bool backfill = true)
{
    if (capacity == 0) throw std::runtime_error("History requires positive capacity");
    if (history.size() != capacity)
    {
        history.assign(capacity, frame);
        initialized = true;
        return;
    }
    if (backfill && !initialized)
    {
        for (auto& slot : history) slot = frame;
    }
    else
    {
        history.push_back(frame);
        history.pop_front();
    }
    initialized = true;
}

/**
 * @brief Flatten history into term-major or frame-major float buffer (modeled on g1_deploy::PackTermMajor).
 */
template <class Frame>
void packObservationHistory(const std::deque<Frame>& history,
                            const std::vector<int>& termDims,
                            bool termMajor,
                            std::vector<float>& out)
{
    if (history.empty()) throw std::runtime_error("Cannot pack empty observation history");
    const size_t singleDim = static_cast<size_t>(history.front().size());
    out.resize(history.size() * singleDim);

    if (termMajor)
    {
        size_t outOffset = 0;
        size_t termOffset = 0;
        for (int termDim : termDims)
        {
            for (const auto& frame : history)
            {
                for (int k = 0; k < termDim; ++k)
                {
                    out[outOffset++] = static_cast<float>(frame[static_cast<int>(termOffset) + k]);
                }
            }
            termOffset += static_cast<size_t>(termDim);
        }
    }
    else
    {
        size_t outOffset = 0;
        for (const auto& frame : history)
        {
            for (size_t k = 0; k < singleDim; ++k)
            {
                out[outOffset++] = static_cast<float>(frame[static_cast<int>(k)]);
            }
        }
    }
}

} // namespace pi_common
