#include "pi_common/sys_utils.h"
#include "pi_common/udp_transport.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fcntl.h>
#include <limits.h>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>
#include <vector>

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
    return "";
}

bool ensureBaseRunning(const std::string& configFile,
                       const std::string& robotParamOverride,
                       uint16_t busCtrlPort,
                       std::string* errOut,
                       int timeoutMs)
{
    std::string reply;
    if (udpRequestReply(busCtrlPort, "ping", reply, 200) && reply.rfind("ok:", 0) == 0)
    {
        return true;
    }

    char exeBuf[PATH_MAX];
    const ssize_t len = ::readlink("/proc/self/exe", exeBuf, sizeof(exeBuf) - 1);
    if (len <= 0)
    {
        if (errOut) *errOut = "Cannot resolve /proc/self/exe to locate pi_base";
        return false;
    }
    exeBuf[len] = '\0';
    std::string exePath(exeBuf);
    const size_t slash = exePath.rfind('/');
    const std::string baseBin = (slash == std::string::npos ? "." : exePath.substr(0, slash)) + "/pi_base";
    if (::access(baseBin.c_str(), X_OK) != 0)
    {
        if (errOut) *errOut = "pi_base not running and executable not found: " + baseBin;
        return false;
    }

    std::vector<std::string> args = {baseBin, "--config", configFile, "--bus-ctrl-port", std::to_string(busCtrlPort)};
    if (!robotParamOverride.empty())
    {
        args.push_back("--robot-param");
        args.push_back(robotParamOverride);
    }

    std::printf("[INFO] pi_base not detected on UDP %u; auto-starting %s (log: /tmp/pi_base.log)...\n",
                busCtrlPort, baseBin.c_str());
    std::fflush(stdout);

    // Double-fork so pi_base runs cleanly detached without leaving a zombie child.
    const pid_t pid = ::fork();
    if (pid < 0)
    {
        if (errOut) *errOut = "fork() failed while auto-starting pi_base";
        return false;
    }
    if (pid == 0)
    {
        ::setsid();
        const pid_t pid2 = ::fork();
        if (pid2 != 0) ::_exit(0);

        const int devNull = ::open("/dev/null", O_RDONLY);
        if (devNull >= 0) { ::dup2(devNull, STDIN_FILENO); ::close(devNull); }
        const int logFd = ::open("/tmp/pi_base.log", O_WRONLY | O_CREAT | O_APPEND, 0644);
        if (logFd >= 0)
        {
            ::dup2(logFd, STDOUT_FILENO);
            ::dup2(logFd, STDERR_FILENO);
            ::close(logFd);
        }

        std::vector<char*> argv;
        argv.reserve(args.size() + 1);
        for (auto& s : args) argv.push_back(s.data());
        argv.push_back(nullptr);
        ::execv(baseBin.c_str(), argv.data());
        ::_exit(127);
    }
    int status = 0;
    ::waitpid(pid, &status, 0);

    const double deadline = monotonicNowSec() + std::max(timeoutMs, 200) * 1e-3;
    while (monotonicNowSec() < deadline)
    {
        if (udpRequestReply(busCtrlPort, "ping", reply, 150) && reply.rfind("ok:", 0) == 0)
        {
            std::printf("[INFO] pi_base is online (UDP %u).\n", busCtrlPort);
            std::fflush(stdout);
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    if (errOut)
    {
        *errOut = "Timed out waiting for auto-started pi_base on UDP " + std::to_string(busCtrlPort) +
                  " (check /tmp/pi_base.log)";
    }
    return false;
}

} // namespace pi_common
