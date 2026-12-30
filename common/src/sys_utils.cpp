#include "pi_common/sys_utils.h"

#include <chrono>
#include <cstdlib>
#include <limits.h>
#include <unistd.h>

namespace pi_common
{

double monotonicNowSec()
{
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}

std::string findRepoRoot(const char* argv0)
{
    char resolved[PATH_MAX];
    if (argv0 && ::realpath(argv0, resolved))
    {
        std::string cur(resolved);
        for (int i = 0; i < 4; ++i)
        {
            const size_t slash = cur.rfind('/');
            if (slash == std::string::npos || slash == 0) break;
            cur.resize(slash);
            const std::string marker = cur + "/apps/locomotion/config/pi_locomotion.json";
            if (::access(marker.c_str(), R_OK) == 0) return cur;
        }
    }
    if (::access("apps/locomotion/config/pi_locomotion.json", R_OK) == 0) return ".";
    return ".";
}

} // namespace pi_common
