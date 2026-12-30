#pragma once

#include <cstdint>
#include <string>

namespace pi_common
{

double monotonicNowSec();
std::string findRepoRoot(const char* argv0);

// Ensure resident pi_base daemon is running on busCtrlPort; auto-launch detached if absent.
bool ensureBaseRunning(const std::string& configFile,
                       const std::string& robotParamOverride,
                       uint16_t busCtrlPort,
                       std::string* errOut = nullptr,
                       int timeoutMs = 4000);

} // namespace pi_common
