/**
 * @file main.cpp
 * @brief Entry point for zero-ROS HighTorque RL inference executable.
 */

#include "hightorque_rl_inference/hightorque_rl_inference.h"

#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits.h>
#include <signal.h>
#include <string>
#include <unistd.h>

namespace
{

std::shared_ptr<hightorque_rl_inference::HighTorqueRLInference> g_app;
std::atomic<int> g_signalCount{0};

void signalHandler(int sig)
{
    int count = g_signalCount.fetch_add(1) + 1;
    if (g_app)
    {
        g_app->requestStop();
    }
    if (count >= 3)
    {
        _exit(130);
    }
    (void)sig;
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

void printUsage(const char* prog)
{
    std::printf(
        "Usage: %s [options]\n"
        "  --config <path>          RL policy config YAML (default: <pkg>/config_example.yaml)\n"
        "  --robot-param <path>     Motor/CANboard YAML (default: <pkg>/config/12dof_STM32H730_pi_lubancat_params.yaml)\n"
        "  --policy-dir <dir>       Directory containing .rknn policy files (default: <pkg>/policy)\n"
        "  --imu-source <mode>      auto | udp | serial (default: auto)\n"
        "  --imu-port <dev>         Yesense IMU serial device (default: /dev/ttyS7)\n"
        "  --imu-baud <baud>        Yesense IMU baudrate (default: 460800)\n"
        "  --joy-dev <dev>          Linux joystick device (default: /dev/input/js0)\n"
        "  --no-joy                 Disable joystick input\n"
        "  --dry-run / --real       Override startup dry_run mode\n"
        "  --auto-dry-run           Automatically run reset + policy preview in dry-run\n"
        "  --lock-dry-run           Set allow_real_output=false\n"
        "  --no-keyboard            Disable TTY keyboard input\n"
        "  --reset-duration <sec>   Override smoothstep reset duration\n"
        "  --monitor-host <ip>      Monitor UDP host (default: 127.0.0.1)\n"
        "  --monitor-port <port>    Monitor UDP port (default: 19870)\n"
        "  --cmd-port <port>        Control command UDP port (default: 19871)\n"
        "  --imu-udp-port <port>    Loopback IMU UDP port (default: 19872)\n"
        "  --bus-ctrl-port <port>   robot_base bus acquire/release UDP port (default: 19873)\n"
        "  -h, --help               Show this help\n",
        prog);
}

} // namespace

int main(int argc, char** argv)
{
    using namespace hightorque_rl_inference;

    const std::string pkgDir = findDefaultPackageDir(argc > 0 ? argv[0] : nullptr);
    RuntimeOptions opts;
    opts.configFile = pkgDir + "/config_example.yaml";
    opts.robotParamFile = pkgDir + "/config/12dof_STM32H730_pi_lubancat_params.yaml";
    opts.policyDir = pkgDir + "/policy";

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

        if (arg == "-h" || arg == "--help") { printUsage(argv[0]); return 0; }
        else if (arg == "--config")         opts.configFile = nextVal("--config");
        else if (arg == "--robot-param")    opts.robotParamFile = nextVal("--robot-param");
        else if (arg == "--policy-dir")     opts.policyDir = nextVal("--policy-dir");
        else if (arg == "--imu-source")     opts.imuSource = nextVal("--imu-source");
        else if (arg == "--imu-port")       opts.imuPort = nextVal("--imu-port");
        else if (arg == "--imu-baud")       opts.imuBaudrate = static_cast<uint32_t>(std::stoul(nextVal("--imu-baud")));
        else if (arg == "--joy-dev")        opts.joyDevice = nextVal("--joy-dev");
        else if (arg == "--no-joy")         opts.enableJoystick = false;
        else if (arg == "--dry-run")        { opts.hasDryRunOverride = true; opts.dryRunOverride = true; }
        else if (arg == "--real")           { opts.hasDryRunOverride = true; opts.dryRunOverride = false; }
        else if (arg == "--auto-dry-run")   { opts.hasAutoDryRunOverride = true; opts.autoDryRunOverride = true; }
        else if (arg == "--lock-dry-run")   { opts.hasAllowRealOverride = true; opts.allowRealOverride = false; }
        else if (arg == "--no-keyboard")    { opts.hasKeyboardOverride = true; opts.keyboardOverride = false; }
        else if (arg == "--reset-duration") opts.resetDurationOverride = std::stod(nextVal("--reset-duration"));
        else if (arg == "--monitor-host")   opts.monitorHost = nextVal("--monitor-host");
        else if (arg == "--monitor-port")   opts.monitorPort = static_cast<uint16_t>(std::stoi(nextVal("--monitor-port")));
        else if (arg == "--cmd-port")       opts.cmdPort = static_cast<uint16_t>(std::stoi(nextVal("--cmd-port")));
        else if (arg == "--imu-udp-port")   opts.imuUdpPort = static_cast<uint16_t>(std::stoi(nextVal("--imu-udp-port")));
        else if (arg == "--bus-ctrl-port")  opts.busCtrlPort = static_cast<uint16_t>(std::stoi(nextVal("--bus-ctrl-port")));
        else
        {
            std::fprintf(stderr, "Unknown argument: %s\n", arg.c_str());
            printUsage(argv[0]);
            return 2;
        }
    }

    signal(SIGINT, signalHandler);
    signal(SIGTERM, signalHandler);

    std::printf("=== HighTorque RL Inference (0-ROS Native C++) ===\n");
    g_app = std::make_shared<HighTorqueRLInference>(opts);
    if (!g_app->init())
    {
        std::fprintf(stderr, "[ERROR] Initialization failed!\n");
        g_app->stop();
        g_app.reset();
        return 1;
    }

    g_app->run();
    g_app->stop();
    g_app.reset();
    std::printf("=== HighTorque RL Inference exited cleanly ===\n");
    return 0;
}
