// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#pragma once

#include <cstdint>
#include <string>

namespace pi_common
{

double monotonicNowSec();
std::string findRepoRoot(const char* argv0);

// Best-effort OS real-time helpers: return false with a diagnostic note when unprivileged (never crash).
bool lockProcessMemory(std::string* noteOut = nullptr);
bool setCurrentThreadRealtime(int priority, const char* threadName = nullptr, std::string* noteOut = nullptr);

// Ensure resident pi_base daemon is running on busCtrlPort; auto-launch detached if absent.
bool ensureBaseRunning(const std::string& configFile,
                       uint16_t busCtrlPort,
                       std::string* errOut = nullptr,
                       int timeoutMs = 4000);

} // namespace pi_common
