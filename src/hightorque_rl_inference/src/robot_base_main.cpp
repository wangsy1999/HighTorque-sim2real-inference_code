/**
 * @file robot_base_main.cpp
 * @brief Zero-ROS resident base daemon for HighTorque Mini Pi 12-DoF.
 *
 * Replaces robot_base.launch (livelybot_power + livelybot_oled + yesense_imu +
 * state_reader_supervisor) in a single lightweight pure-C++ executable:
 * - Reads battery BMS over SocketCAN (can0)
 * - Reads Yesense IMU over serial (/dev/ttyS7 @ 460800), broadcasts binary
 *   ImuUdpPacket to hightorque_rl_inference (127.0.0.1:19872) and JSON IMU
 *   telemetry to monitor/joint_monitor.py (127.0.0.1:19870)
 * - Updates onboard OLED UART display (/dev/ttyS4 @ 115200) with IP, battery
 *   voltage, IMU RPY, and motor online flags
 * - Supervises hightorque_state_reader so the web monitor receives live joint
 *   states when inference is not running, automatically yielding /dev/ttyACM*
 *   upon UDP "acquire" request on 127.0.0.1:19873 or whenever
 *   hightorque_rl_inference is detected in /proc.
 */

#include "hightorque_rl_inference/hardware/motor_driver.h"
#include "hightorque_rl_inference/hardware/oled_display.h"
#include "hightorque_rl_inference/hardware/power_bms.h"
#include "hightorque_rl_inference/hardware/yesense_imu.h"
#include "hightorque_rl_inference/telemetry_udp.h"

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dirent.h>
#include <fstream>
#include <limits.h>
#include <mutex>
#include <signal.h>
#include <string>
#include <sys/wait.h>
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

double monotonicNowSec()
{
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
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

std::string findSiblingBinary(const char* argv0, const std::string& binName)
{
    char resolved[PATH_MAX];
    if (argv0 && ::realpath(argv0, resolved))
    {
        std::string cur(resolved);
        const size_t slash = cur.rfind('/');
        if (slash != std::string::npos)
        {
            std::string sibling = cur.substr(0, slash + 1) + binName;
            if (::access(sibling.c_str(), X_OK) == 0)
            {
                return sibling;
            }
        }
    }
    return binName;
}

bool isProcessRunningByName(const std::string& exeName)
{
    const pid_t selfPid = ::getpid();
    DIR* dir = ::opendir("/proc");
    if (!dir)
    {
        return false;
    }
    struct dirent* entry = nullptr;
    bool found = false;
    while ((entry = ::readdir(dir)) != nullptr)
    {
        if (entry->d_name[0] < '0' || entry->d_name[0] > '9')
        {
            continue;
        }
        const pid_t pid = static_cast<pid_t>(std::atoi(entry->d_name));
        if (pid == selfPid)
        {
            continue;
        }
        std::ifstream ifs(std::string("/proc/") + entry->d_name + "/cmdline", std::ios::binary);
        if (!ifs.is_open())
        {
            continue;
        }
        std::string argv0;
        if (!std::getline(ifs, argv0, '\0') || argv0.empty())
        {
            continue;
        }
        const size_t slash = argv0.rfind('/');
        const std::string base = (slash == std::string::npos) ? argv0 : argv0.substr(slash + 1);
        if (base == exeName)
        {
            found = true;
            break;
        }
    }
    ::closedir(dir);
    return found;
}

class StateReaderChild
{
public:
    StateReaderChild(std::string binPath,
                     std::string configFile,
                     std::string robotParamFile,
                     std::string monitorHost,
                     uint16_t monitorPort,
                     double rateHz)
        : binPath_(std::move(binPath)),
          configFile_(std::move(configFile)),
          robotParamFile_(std::move(robotParamFile)),
          monitorHost_(std::move(monitorHost)),
          monitorPort_(monitorPort),
          rateHz_(rateHz)
    {
    }

    ~StateReaderChild()
    {
        stop(2000);
    }

    bool isAlive()
    {
        std::lock_guard<std::mutex> lk(mutex_);
        return checkAliveLocked();
    }

    void startIfNeeded()
    {
        std::lock_guard<std::mutex> lk(mutex_);
        if (checkAliveLocked())
        {
            return;
        }
        const double now = monotonicNowSec();
        if (now - lastSpawnSec_ < 1.5)
        {
            return;
        }
        lastSpawnSec_ = now;

        pid_t pid = ::fork();
        if (pid == 0)
        {
            std::string portStr = std::to_string(monitorPort_);
            std::string rateStr = std::to_string(rateHz_);
            const char* args[] = {
                binPath_.c_str(),
                "--config", configFile_.c_str(),
                "--robot-param", robotParamFile_.c_str(),
                "--monitor-host", monitorHost_.c_str(),
                "--monitor-port", portStr.c_str(),
                "--rate", rateStr.c_str(),
                nullptr
            };
            ::execvp(binPath_.c_str(), const_cast<char* const*>(args));
            std::fprintf(stderr, "[robot_base] execvp(%s) failed\n", binPath_.c_str());
            _exit(127);
        }
        else if (pid > 0)
        {
            childPid_ = pid;
            std::printf("[robot_base] Started read-only state reader (pid=%d)\n", pid);
            std::fflush(stdout);
        }
    }

    void stop(int timeoutMs)
    {
        std::lock_guard<std::mutex> lk(mutex_);
        if (!checkAliveLocked())
        {
            return;
        }
        const pid_t pid = childPid_;
        std::printf("[robot_base] Stopping read-only state reader (pid=%d)...\n", pid);
        ::kill(pid, SIGINT);

        const int steps = std::max(1, timeoutMs / 20);
        for (int i = 0; i < steps; ++i)
        {
            if (!checkAliveLocked())
            {
                return;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        ::kill(pid, SIGTERM);
        for (int i = 0; i < 25; ++i)
        {
            if (!checkAliveLocked())
            {
                return;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        ::kill(pid, SIGKILL);
        int status = 0;
        ::waitpid(pid, &status, 0);
        childPid_ = -1;
    }

private:
    bool checkAliveLocked()
    {
        if (childPid_ <= 0)
        {
            return false;
        }
        int status = 0;
        pid_t ret = ::waitpid(childPid_, &status, WNOHANG);
        if (ret == 0)
        {
            return true;
        }
        childPid_ = -1;
        return false;
    }

    std::string binPath_;
    std::string configFile_;
    std::string robotParamFile_;
    std::string monitorHost_;
    uint16_t monitorPort_{19870};
    double rateHz_{50.0};

    std::mutex mutex_;
    pid_t childPid_{-1};
    double lastSpawnSec_{0.0};
};

} // namespace

int main(int argc, char** argv)
{
    using namespace hightorque_rl_inference;

    signal(SIGINT, signalHandler);
    signal(SIGTERM, signalHandler);

    const std::string pkgDir = findDefaultPackageDir(argc > 0 ? argv[0] : nullptr);
    std::string configFile = pkgDir + "/config_example.yaml";
    std::string robotParamFile = pkgDir + "/config/12dof_STM32H730_pi_lubancat_params.yaml";
    std::string canIface = "can0";
    std::string oledPort = "/dev/ttyS4";
    std::string imuPort = "/dev/ttyS7";
    uint32_t imuBaud = 460800;
    std::string monitorHost = "127.0.0.1";
    uint16_t monitorPort = kDefaultMonitorUdpPort;
    uint16_t imuUdpPort = kDefaultImuUdpPort;
    uint16_t busCtrlPort = kDefaultBusCtrlUdpPort;
    bool enablePower = true;
    bool enableOled = true;
    bool enableImu = true;
    bool enableStateReader = true;
    double readerRateHz = 50.0;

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
        if (arg == "--config")             configFile = nextVal("--config");
        else if (arg == "--robot-param")   robotParamFile = nextVal("--robot-param");
        else if (arg == "--can-iface")     canIface = nextVal("--can-iface");
        else if (arg == "--oled-port")     oledPort = nextVal("--oled-port");
        else if (arg == "--imu-port")      imuPort = nextVal("--imu-port");
        else if (arg == "--imu-baud")      imuBaud = static_cast<uint32_t>(std::stoul(nextVal("--imu-baud")));
        else if (arg == "--monitor-host")  monitorHost = nextVal("--monitor-host");
        else if (arg == "--monitor-port")  monitorPort = static_cast<uint16_t>(std::stoi(nextVal("--monitor-port")));
        else if (arg == "--imu-udp-port")  imuUdpPort = static_cast<uint16_t>(std::stoi(nextVal("--imu-udp-port")));
        else if (arg == "--bus-ctrl-port") busCtrlPort = static_cast<uint16_t>(std::stoi(nextVal("--bus-ctrl-port")));
        else if (arg == "--rate")          readerRateHz = std::stod(nextVal("--rate"));
        else if (arg == "--no-power")      enablePower = false;
        else if (arg == "--no-oled")       enableOled = false;
        else if (arg == "--no-imu")        enableImu = false;
        else if (arg == "--no-state-reader") enableStateReader = false;
        else if (arg == "-h" || arg == "--help")
        {
            std::printf(
                "Usage: %s [options]\n"
                "  --config <yaml>        Policy config YAML\n"
                "  --robot-param <yaml>   Motor/CANboard YAML\n"
                "  --can-iface <can0>     BMS SocketCAN interface (default: can0)\n"
                "  --oled-port <dev>      OLED UART device (default: /dev/ttyS4)\n"
                "  --imu-port <dev>       Yesense IMU serial device (default: /dev/ttyS7)\n"
                "  --imu-baud <baud>      Yesense IMU baudrate (default: 460800)\n"
                "  --no-power / --no-oled / --no-imu / --no-state-reader\n",
                argv[0]);
            return 0;
        }
    }

    std::printf("=== HighTorque Robot Base Daemon (0-ROS Native C++) ===\n");

    MonitorTelemetryUdp monitorPub;
    monitorPub.init(monitorHost, monitorPort);

    UdpSender imuBroadcast;
    imuBroadcast.init("127.0.0.1", imuUdpPort);

    // Determine CAN port motor counts from hardware YAML for OLED layout
    int canCounts[4] = {6, 6, 0, 0};
    {
        hightorque_hw::RobotHardwareConfig hwCfg;
        if (hightorque_hw::RobotHardwareConfig::loadFromYaml(robotParamFile, hwCfg) &&
            !hwCfg.canboards.empty())
        {
            for (size_t i = 0; i < 4; ++i)
            {
                canCounts[i] = (i < hwCfg.canboards[0].ports.size())
                                   ? static_cast<int>(hwCfg.canboards[0].ports[i].motors.size())
                                   : 0;
            }
        }
    }

    hightorque_hw::OledDisplay oled;
    if (enableOled)
    {
        std::string oledErr;
        if (!oled.open(oledPort, canCounts[0], canCounts[1], canCounts[2], canCounts[3], &oledErr))
        {
            std::fprintf(stderr, "[robot_base] WARN: OLED unavailable (%s)\n", oledErr.c_str());
        }
    }

    hightorque_hw::PowerBmsDriver bms;
    if (enablePower)
    {
        std::string bmsErr;
        if (!bms.start(
                canIface,
                [&](const hightorque_hw::PowerBmsState& st) {
                    monitorPub.publishBattery(st);
                },
                &bmsErr))
        {
            std::fprintf(stderr, "[robot_base] WARN: Power BMS unavailable (%s)\n", bmsErr.c_str());
        }
    }

    std::mutex imuMutex;
    hightorque_hw::ImuSample latestImu;
    double lastImuRecvSec = 0.0;
    double lastMonitorImuPubSec = 0.0;

    hightorque_hw::YesenseImuDriver imuDriver;
    if (enableImu)
    {
        std::string imuErr;
        if (!imuDriver.start(
                imuPort, imuBaud,
                [&](const hightorque_hw::ImuSample& s) {
                    // Forward full-rate binary IMU packet to inference process
                    ImuUdpPacket pkt;
                    pkt.timestampSec = s.timestampSec;
                    pkt.qw = s.qw; pkt.qx = s.qx; pkt.qy = s.qy; pkt.qz = s.qz;
                    pkt.rollRad = s.rollRad; pkt.pitchRad = s.pitchRad; pkt.yawRad = s.yawRad;
                    pkt.gxRadS = s.gxRadS; pkt.gyRadS = s.gyRadS; pkt.gzRadS = s.gzRadS;
                    pkt.axMS2 = s.axMS2; pkt.ayMS2 = s.ayMS2; pkt.azMS2 = s.azMS2;
                    imuBroadcast.sendBytes(&pkt, sizeof(pkt));

                    const double now = monotonicNowSec();
                    {
                        std::lock_guard<std::mutex> lk(imuMutex);
                        latestImu = s;
                        lastImuRecvSec = now;
                    }
                    // Rate-limit JSON IMU to monitor (~100 Hz max)
                    if (now - lastMonitorImuPubSec >= 0.01)
                    {
                        lastMonitorImuPubSec = now;
                        monitorPub.publishImu(s);
                    }
                },
                &imuErr))
        {
            std::fprintf(stderr, "[robot_base] WARN: Yesense IMU unavailable (%s)\n", imuErr.c_str());
        }
    }

    const std::string readerBin = findSiblingBinary(argc > 0 ? argv[0] : nullptr, "hightorque_state_reader");
    StateReaderChild stateReader(readerBin, configFile, robotParamFile, monitorHost, monitorPort, readerRateHz);

    UdpReceiver busCtrl;
    if (!busCtrl.bind(busCtrlPort, "127.0.0.1"))
    {
        std::fprintf(stderr, "[robot_base] WARN: Could not bind bus control UDP port %u\n", busCtrlPort);
    }

    double pausedUntilSec = 0.0;
    double lastInferenceSeenSec = 0.0;
    double lastOledTickSec = 0.0;
    int oledIpCounter = 10;

    std::printf("[robot_base] Running (bus_ctrl=127.0.0.1:%u, imu_out=127.0.0.1:%u, monitor=%s:%u).\n",
                busCtrlPort, imuUdpPort, monitorHost.c_str(), monitorPort);
    std::fflush(stdout);

    while (!g_quit.load())
    {
        // 1. Handle acquire / release UDP RPC from hightorque_rl_inference
        if (busCtrl.isOpen())
        {
            char reqBuf[64];
            struct sockaddr_in peer{};
            ssize_t n = busCtrl.recvFrom(reqBuf, sizeof(reqBuf) - 1, 50, &peer);
            if (n > 0)
            {
                reqBuf[n] = '\0';
                std::string req(reqBuf, static_cast<size_t>(n));
                if (req.find("acquire") == 0)
                {
                    pausedUntilSec = monotonicNowSec() + 4.0;
                    stateReader.stop(2000);
                    busCtrl.replyTo(peer, "ok:released");
                }
                else if (req.find("release") == 0)
                {
                    pausedUntilSec = 0.0;
                    busCtrl.replyTo(peer, "ok:resuming");
                }
            }
        }
        else
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }

        const double now = monotonicNowSec();

        // 2. Supervise auto-yielding read-only state reader
        if (enableStateReader)
        {
            const bool inferenceAlive = isProcessRunningByName("hightorque_rl_inference");
            if (inferenceAlive)
            {
                lastInferenceSeenSec = now;
                if (stateReader.isAlive())
                {
                    stateReader.stop(2000);
                }
            }
            else if (now >= pausedUntilSec && (now - lastInferenceSeenSec) >= 0.5)
            {
                stateReader.startIfNeeded();
            }
        }

        // 3. Refresh OLED screen (~5 Hz)
        if (oled.isOpen() && (now - lastOledTickSec) >= 0.2)
        {
            lastOledTickSec = now;
            if (++oledIpCounter >= 10)
            {
                oledIpCounter = 0;
                oled.sendIpAddresses();
            }
            hightorque_hw::PowerBmsState bmsSnap;
            if (bms.getLatest(bmsSnap))
            {
                oled.sendBatteryVolt(bmsSnap.voltageV);
            }
            float rpy[3] = {0.0f, 0.0f, 0.0f};
            bool imuOnline = false;
            {
                std::lock_guard<std::mutex> lk(imuMutex);
                if (latestImu.valid && (now - lastImuRecvSec) < 0.5)
                {
                    imuOnline = true;
                    rpy[0] = static_cast<float>(latestImu.rollRad);
                    rpy[1] = static_cast<float>(latestImu.pitchRad);
                    rpy[2] = static_cast<float>(latestImu.yawRad);
                }
            }
            oled.sendImuStatus(imuOnline, rpy);
        }
    }

    std::printf("[robot_base] Shutting down cleanly...\n");
    stateReader.stop(2000);
    imuDriver.stop();
    bms.stop();
    oled.close();
    busCtrl.close();
    std::printf("[robot_base] Exited cleanly.\n");
    return 0;
}
