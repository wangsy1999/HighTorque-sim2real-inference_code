#include "pi_locomotion_options.h"
#include "pi_common/sys_utils.h"

#include <iostream>
#include <stdexcept>

namespace pi_locomotion
{

Options parseOptions(int argc, char** argv)
{
    Options opts;
    opts.program = (argc > 0 && argv[0]) ? argv[0] : "pi_locomotion";
    const std::string root = pi_common::findRepoRoot(argc > 0 ? argv[0] : nullptr);
#ifdef PI_LOCOMOTION_DEFAULT_CONFIG
    opts.configFile = PI_LOCOMOTION_DEFAULT_CONFIG;
#else
    opts.configFile = root + "/apps/locomotion/config/pi_locomotion.json";
#endif
    opts.robotParamFile = root + "/hardware/config/12dof_STM32H730_pi_lubancat_params.yaml";

    int diagModes = 0;
    for (int i = 1; i < argc; ++i)
    {
        const std::string arg(argv[i]);
        auto nextVal = [&](const char* flag) -> std::string {
            if (i + 1 >= argc) throw std::invalid_argument(std::string("Missing value for ") + flag);
            return std::string(argv[++i]);
        };
        if (arg == "-h" || arg == "--help") { opts.mode = Mode::Help; return opts; }
        else if (arg == "--check-policy")   { opts.mode = Mode::CheckPolicy; ++diagModes; }
        else if (arg == "--check-joystick") { opts.mode = Mode::CheckJoystick; ++diagModes; }
        else if (arg == "--read-only")      { opts.mode = Mode::ReadOnly; ++diagModes; }
        else if (arg == "--config")         opts.configFile = nextVal("--config");
        else if (arg == "--robot-param")    opts.robotParamFile = nextVal("--robot-param");
        else if (arg == "--policy")         opts.policyPathOverride = nextVal("--policy");
        else if (arg == "--imu-source")     opts.imuSource = nextVal("--imu-source");
        else if (arg == "--imu-port")       opts.imuPort = nextVal("--imu-port");
        else if (arg == "--imu-baud")       opts.imuBaudrate = static_cast<uint32_t>(std::stoul(nextVal("--imu-baud")));
        else if (arg == "--joystick" || arg == "--joy-dev") opts.joyDevice = nextVal("--joystick");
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
        else throw std::invalid_argument("Unknown argument: " + arg);
    }
    if (diagModes > 1) throw std::invalid_argument("Choose only one diagnostic mode");
    return opts;
}

void printUsage(const std::string& program)
{
    std::cout << "Usage: " << program << " [--config JSON] [--robot-param YAML] [--policy RKNN]\n"
              << "Diagnostic modes: --check-policy | --check-joystick [--joystick DEV] | --read-only\n"
              << "Runtime flags:    --dry-run | --real | --auto-dry-run | --lock-dry-run | --no-joy | --no-keyboard\n"
              << "Transport/IMU:    --imu-source auto|udp|serial --imu-port DEV --reset-duration SEC\n";
}

} // namespace pi_locomotion
