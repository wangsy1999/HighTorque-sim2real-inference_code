// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#pragma once

#include <atomic>
#include <csignal>
#include <unistd.h>

namespace pi_common
{

// Signal handler only writes atomic flag; control loops perform safe damping & cleanup.
inline std::atomic<bool> g_stopRequested{false};
inline std::atomic<int> g_signalCount{0};

inline void requestStopSignal(int)
{
    g_stopRequested.store(true);
    if (g_signalCount.fetch_add(1) + 1 >= 3)
    {
        ::_exit(130);
    }
}

inline bool stopRequested()
{
    return g_stopRequested.load();
}

inline void installSignalHandlers()
{
    std::signal(SIGINT, requestStopSignal);
    std::signal(SIGTERM, requestStopSignal);
    std::signal(SIGHUP, requestStopSignal);
}

} // namespace pi_common
