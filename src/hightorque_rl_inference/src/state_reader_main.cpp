/**
 * @file state_reader_main.cpp
 * @brief Zero-ROS read-only motor state reader for HighTorque Mini Pi.
 *        Only sends sendGetMotorStateCmd() (never energizes motors) and streams
 *        joint states over loopback UDP JSON to monitor/joint_monitor.py.
 */

#include "hightorque_rl_inference/hardware/motor_driver.h"
#include "hightorque_rl_inference/policy_core.h"
#include "hightorque_rl_inference/telemetry_udp.h"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits.h>
#include <signal.h>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

namespace
{

std::atomic<bool> g_quit{false};

void signalHandler(int)
{
    g_quit.store(true);
}

std::string findDefaultPackageDir(const char* argv0)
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
            std::string candidate = cur + "/src/hightorque_rl_inference/config_example.yaml";
            if (::access(candidate.c_str(), R_OK) == 0)
            {
                return cur + "/src/hightorque_rl_inference";
            }
            candidate = cur + "/config_example.yaml";
            if (::access(candidate.c_str(), R_OK) == 0)
            {
                return cur;
            }
        }
    }
    if (::access("src/hightorque_rl_inference/config_example.yaml", R_OK) == 0)
    {
        return "src/hightorque_rl_inference";
    }
    return ".";
}

} // namespace

int main(int argc, char** argv)
{
    using namespace hightorque_rl_inference;

    signal(SIGINT, signalHandler);
    signal(SIGTERM, signalHandler);

    const std::string pkgDir = findDefaultPackageDir(argc > 0 ? argv[0] : nullptr);
    std::string configFile = pkgDir + "/config_example.yaml";
    std::string robotParamFile = pkgDir + "/config/12dof_STM32H730_pi_lubancat_params.yaml";
    std::string monitorHost = "127.0.0.1";
    uint16_t monitorPort = kDefaultMonitorUdpPort;
    double rateHz = 50.0;

    for (int i = 1; i < argc; ++i)
    {
        const std::string arg(argv[i]);
        auto nextVal = [&](const char* flag) -> std::string {
            if (i + 1 >= argc)
            {
                std::fprintf(stderr, "Missing value for %s\n", flag);
                std::exit(2);
            }
            return std::string(argv[++i]);
        };
        if (arg == "--config")            configFile = nextVal("--config");
        else if (arg == "--robot-param")  robotParamFile = nextVal("--robot-param");
        else if (arg == "--monitor-host") monitorHost = nextVal("--monitor-host");
        else if (arg == "--monitor-port") monitorPort = static_cast<uint16_t>(std::stoi(nextVal("--monitor-port")));
        else if (arg == "--rate")         rateHz = std::stod(nextVal("--rate"));
        else if (arg == "-h" || arg == "--help")
        {
            std::printf("Usage: %s [--config YAML] [--robot-param YAML] [--monitor-host IP] [--monitor-port PORT] [--rate HZ]\n",
                        argv[0]);
            return 0;
        }
    }

    if (rateHz <= 1.0) rateHz = 50.0;

    std::string yamlErr;
    PolicyConfig cfg = PolicyConfig::loadFromYaml(configFile, &yamlErr);
    PolicyCore core(cfg);

    MonitorTelemetryUdp monitorPub;
    monitorPub.init(monitorHost, monitorPort);

    std::printf("[state_reader] Opening native MotorRobot in READ-ONLY mode...\n");
    hightorque_hw::MotorRobot rb;
    std::string err;
    if (!rb.init(robotParamFile, &g_quit, &err))
    {
        std::fprintf(stderr, "[state_reader] Init failed: %s\n", err.c_str());
        return 1;
    }

    if (rb.motorCount() < static_cast<size_t>(cfg.numActions))
    {
        std::fprintf(stderr, "[state_reader] Detected %zu motors, expected at least %d.\n",
                     rb.motorCount(), cfg.numActions);
        rb.shutdown();
        return 1;
    }
    for (int i = 0; i < cfg.numActions; ++i)
    {
        const int mIdx = cfg.mapIndex[static_cast<size_t>(i)];
        if (mIdx < 0 || mIdx >= static_cast<int>(rb.motorCount()))
        {
            std::fprintf(stderr, "[state_reader] Invalid map_index[%d]=%d.\n", i, mIdx);
            rb.shutdown();
            return 1;
        }
    }

    std::printf("[state_reader] Streaming read-only joint states to %s:%u @ %.1f Hz (motors RELAXED).\n",
                monitorHost.c_str(), monitorPort, rateHz);
    std::fflush(stdout);

    const auto period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(1.0 / rateHz));
    auto nextTick = std::chrono::steady_clock::now();

    std::vector<double> q(static_cast<size_t>(cfg.numActions), 0.0);
    std::vector<double> dq(static_cast<size_t>(cfg.numActions), 0.0);
    std::vector<double> tau(static_cast<size_t>(cfg.numActions), 0.0);

    while (!g_quit.load())
    {
        rb.sendGetMotorStateCmd();

        bool allValid = true;
        for (int i = 0; i < cfg.numActions; ++i)
        {
            const size_t idx = static_cast<size_t>(i);
            const int mIdx = cfg.mapIndex[idx];
            const auto ms = rb.motor(static_cast<size_t>(mIdx))->getState();
            if (!std::isfinite(ms.position) || std::abs(ms.position) > 900.0f)
            {
                allValid = false;
                break;
            }
            q[idx] = core.motorToRobotPos(i, static_cast<double>(ms.position));
            dq[idx] = core.motorToRobotVel(i, static_cast<double>(ms.velocity));
            tau[idx] = static_cast<double>(ms.torque) * cfg.motorDirection[idx];
        }

        if (allValid)
        {
            monitorPub.publishState(q, dq, tau);
        }
        monitorPub.publishEnable(false, "IDLE_MONITOR", 0.0, 0.0, 0.0);

        nextTick += period;
        const auto now = std::chrono::steady_clock::now();
        if (nextTick > now)
        {
            std::this_thread::sleep_until(nextTick);
        }
        else
        {
            nextTick = now;
        }
    }

    std::printf("[state_reader] Releasing motor serial bus cleanly...\n");
    rb.shutdown();
    return 0;
}
