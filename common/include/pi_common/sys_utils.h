#pragma once

#include <string>

namespace pi_common
{

double monotonicNowSec();
std::string findRepoRoot(const char* argv0);

} // namespace pi_common
