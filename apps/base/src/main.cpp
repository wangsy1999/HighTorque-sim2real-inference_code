// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#include "hightorque_hw/motor_driver.h"
#include "hightorque_hw/oled_display.h"
#include "hightorque_hw/power_bms.h"
#include "hightorque_hw/yesense_imu.h"
#include "pi_common/config_utils.h"
#include "pi_common/control_signals.h"
#include "pi_common/monitor_publisher.h"
#include "pi_common/sys_utils.h"
#include "readonly_motor_monitor.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <dirent.h>
#include <fstream>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

namespace
{

bool isProcessRunningByName(const std::string& exeName)
{
    const pid_t selfPid = ::getpid();
    DIR* dir = ::opendir("/proc");
    if (!dir) return false;
    struct dirent* entry = nullptr;
    bool found = false;
    while ((entry = ::readdir(dir)) != nullptr)
    {
        if (entry->d_name[0] < '0' || entry->d_name[0] > '9') continue;
        if (static_cast<pid_t>(std::atoi(entry->d_name)) == selfPid) continue;
        std::ifstream ifs(std::string("/proc/") + entry->d_name + "/cmdline", std::ios::binary);
        std::string argv0;
        if (!ifs.is_open() || !std::getline(ifs, argv0, '\0') || argv0.empty()) continue;
        const size_t slash = argv0.rfind('/');
        const std::string base = (slash == std::string::npos) ? argv0 : argv0.substr(slash + 1);
        if (base == exeName) { found = true; break; }
    }
    ::closedir(dir);
    return found;
}

struct BaseOptions
{
    std::string configFile;
    std::string robotParamFile;
    std::string canIface;
    std::string oledPort;
    std::string imuPort;
    uint32_t imuBaud{0};
    std::string monitorHost;
    uint16_t monitorPort{0};
    uint16_t imuUdpPort{0};
    uint16_t busCtrlPort{0};
    bool enablePower{true};
    bool enableOled{true};
    bool enableImu{true};
    bool enableStateReader{true};
    double readerRateHz{50.0};
};

int parseArgs(int argc, char** argv, BaseOptions& opts)
{
    for (int i = 1; i < argc; ++i)
    {
        const std::string arg(argv[i]);
        if (arg == "--config")
        {
            if (i + 1 >= argc) throw std::invalid_argument("Missing value for --config");
            opts.configFile = argv[++i];
        }
        else if (arg == "--no-power")        opts.enablePower = false;
        else if (arg == "--no-oled")         opts.enableOled = false;
        else if (arg == "--no-imu")          opts.enableImu = false;
        else if (arg == "--no-state-reader") opts.enableStateReader = false;
        else if (arg == "-h" || arg == "--help")
        {
            std::printf("Usage: %s [--config JSON] [--no-power] [--no-oled] [--no-imu] [--no-state-reader]\n", argv[0]);
            return 1;
        }
        else
        {
            throw std::invalid_argument("Unknown argument: " + arg);
        }
    }

    if (opts.configFile.empty())
    {
        const std::string root = pi_common::findRepoRoot(argc > 0 ? argv[0] : nullptr);
        if (!root.empty()) opts.configFile = root + "/apps/locomotion/config/pi_locomotion.json";
    }

    const auto r = pi_common::ConfigReader::fromFile(opts.configFile);
    const auto hw = r.sub("hardware");
    const auto rt = r.sub("runtime");

    opts.robotParamFile = hw.relPath("robot_param_path");
    hw.read("can_iface", opts.canIface);
    hw.read("oled_port", opts.oledPort);
    hw.read("imu_port", opts.imuPort);
    hw.read("imu_baud", opts.imuBaud);

    rt.read("monitor_host", opts.monitorHost);
    rt.readPort("monitor_port", opts.monitorPort);
    rt.readPort("imu_udp_port", opts.imuUdpPort);
    rt.readPort("bus_ctrl_port", opts.busCtrlPort);
    return 0;
}

} // namespace

int main(int argc, char** argv)
{
    pi_common::installSignalHandlers();

    BaseOptions opts;
    try
    {
        if (parseArgs(argc, argv, opts) != 0) return 0;
    }
    catch (const std::exception& e)
    {
        std::fprintf(stderr, "[pi_base] Error: %s\n", e.what());
        return 1;
    }

    hightorque_hw::RobotHardwareConfig hwCfg;
    std::string hwErr;
    if (!hightorque_hw::RobotHardwareConfig::loadFromYaml(opts.robotParamFile, hwCfg, &hwErr) || hwCfg.canboards.empty())
    {
        std::fprintf(stderr, "[pi_base] Error: Failed to load robot hardware YAML (%s): %s\n",
                     opts.robotParamFile.c_str(), hwErr.c_str());
        return 1;
    }
    int canCounts[4] = {0, 0, 0, 0};
    for (size_t i = 0; i < 4 && i < hwCfg.canboards[0].ports.size(); ++i)
    {
        canCounts[i] = static_cast<int>(hwCfg.canboards[0].ports[i].motors.size());
    }

    pi_common::UdpReceiver busCtrl;
    if (!busCtrl.bind(opts.busCtrlPort, "127.0.0.1"))
    {
        std::fprintf(stderr, "[pi_base] Error: Could not bind bus control UDP port %u (is another pi_base already running?)\n",
                     opts.busCtrlPort);
        return 1;
    }

    std::printf("=== HighTorque Mini Pi Base Daemon (0-ROS Native C++) ===\n");

    pi_common::MonitorPublisher monitorPub;
    monitorPub.init(opts.monitorHost, opts.monitorPort);

    pi_common::UdpSender imuBroadcast;
    imuBroadcast.init("127.0.0.1", opts.imuUdpPort);

    hightorque_hw::OledDisplay oled;
    if (opts.enableOled)
    {
        std::string oledErr;
        if (!oled.open(opts.oledPort, canCounts[0], canCounts[1], canCounts[2], canCounts[3], &oledErr))
        {
            std::fprintf(stderr, "[pi_base] WARN: OLED unavailable (%s)\n", oledErr.c_str());
        }
    }

    hightorque_hw::PowerBmsDriver bms;
    if (opts.enablePower)
    {
        std::string bmsErr;
        if (!bms.start(opts.canIface, nullptr, &bmsErr))
        {
            std::fprintf(stderr, "[pi_base] WARN: Power BMS unavailable (%s)\n", bmsErr.c_str());
        }
    }

    std::mutex imuMutex;
    hightorque_hw::ImuSample latestImu;
    double lastImuRecvSec = 0.0;
    double lastMonitorImuPubSec = 0.0;

    hightorque_hw::YesenseImuDriver imuDriver;
    if (opts.enableImu)
    {
        std::string imuErr;
        if (!imuDriver.start(
                opts.imuPort, opts.imuBaud,
                [&](const hightorque_hw::ImuSample& s) {
                    pi_common::ImuUdpPacket pkt;
                    pkt.timestampSec = s.timestampSec;
                    pkt.qw = s.qw; pkt.qx = s.qx; pkt.qy = s.qy; pkt.qz = s.qz;
                    pkt.rollRad = s.rollRad; pkt.pitchRad = s.pitchRad; pkt.yawRad = s.yawRad;
                    pkt.gxRadS = s.gxRadS; pkt.gyRadS = s.gyRadS; pkt.gzRadS = s.gzRadS;
                    pkt.axMS2 = s.axMS2; pkt.ayMS2 = s.ayMS2; pkt.azMS2 = s.azMS2;
                    imuBroadcast.sendBytes(&pkt, sizeof(pkt));

                    const double now = pi_common::monotonicNowSec();
                    {
                        std::lock_guard<std::mutex> lk(imuMutex);
                        latestImu = s;
                        lastImuRecvSec = now;
                    }
                    if (now - lastMonitorImuPubSec >= 0.01)
                    {
                        lastMonitorImuPubSec = now;
                        monitorPub.publishImu(s);
                    }
                },
                &imuErr))
        {
            std::fprintf(stderr, "[pi_base] WARN: Yesense IMU unavailable (%s)\n", imuErr.c_str());
        }
    }

    pi_base::ReadOnlyMotorMonitor motorMonitor(opts.configFile, opts.robotParamFile, &monitorPub, opts.readerRateHz);

    const size_t totalMotors = static_cast<size_t>(canCounts[0] + canCounts[1] + canCounts[2] + canCounts[3]);
    std::vector<uint8_t> remoteMotorStatus(totalMotors, 0);
    double lastRemoteStatusSec = 0.0;

    double pausedUntilSec = 0.0;
    double lastInferenceSeenSec = 0.0;
    double lastOledTickSec = 0.0;
    int oledIpCounter = 10;

    std::printf("[pi_base] Running (bus_ctrl=127.0.0.1:%u, imu_out=127.0.0.1:%u, monitor=%s:%u).\n",
                opts.busCtrlPort, opts.imuUdpPort, opts.monitorHost.c_str(), opts.monitorPort);
    std::fflush(stdout);

    while (!pi_common::stopRequested())
    {
        if (busCtrl.isOpen())
        {
            char reqBuf[128];
            struct sockaddr_in peer{};
            const ssize_t n = busCtrl.recvFrom(reqBuf, sizeof(reqBuf) - 1, 50, &peer);
            if (n > 0)
            {
                reqBuf[n] = '\0';
                const std::string req(reqBuf, static_cast<size_t>(n));
                if (req.find("ping") == 0)
                {
                    busCtrl.replyTo(peer, "ok:pong");
                }
                else if (req.find("acquire") == 0)
                {
                    pausedUntilSec = pi_common::monotonicNowSec() + 4.0;
                    motorMonitor.stop();
                    busCtrl.replyTo(peer, "ok:released");
                }
                else if (req.find("release") == 0)
                {
                    pausedUntilSec = 0.0;
                    lastRemoteStatusSec = 0.0;
                    busCtrl.replyTo(peer, "ok:resuming");
                }
                else if (req.find("motors ") == 0)
                {
                    const std::string bits = req.substr(7);
                    remoteMotorStatus.assign(totalMotors, 0);
                    for (size_t i = 0; i < bits.size() && i < totalMotors; ++i)
                        remoteMotorStatus[i] = (bits[i] == '1') ? 1 : 0;
                    lastRemoteStatusSec = pi_common::monotonicNowSec();
                }
            }
        }
        else
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }

        const double now = pi_common::monotonicNowSec();
        if (opts.enableStateReader)
        {
            if (isProcessRunningByName("pi_locomotion"))
            {
                lastInferenceSeenSec = now;
                if (motorMonitor.isRunning()) motorMonitor.stop();
            }
            else if (now >= pausedUntilSec && (now - lastInferenceSeenSec) >= 0.5)
            {
                motorMonitor.startIfNeeded();
            }
        }

        if (oled.isOpen() && (now - lastOledTickSec) >= 0.2)
        {
            lastOledTickSec = now;
            if (++oledIpCounter >= 10)
            {
                oledIpCounter = 0;
                oled.sendIpAddresses();
            }
            hightorque_hw::PowerBmsState bmsSnap;
            if (bms.getLatest(bmsSnap)) oled.sendBatteryVolt(bmsSnap.voltageV);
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

            std::vector<uint8_t> motorsToShow(totalMotors, 0);
            if (lastRemoteStatusSec > 0.0 && (now - lastRemoteStatusSec) < 1.0)
            {
                motorsToShow = remoteMotorStatus;
            }
            else
            {
                motorMonitor.getMotorOnline(motorsToShow, 1.0);
                if (motorsToShow.size() != totalMotors) motorsToShow.resize(totalMotors, 0);
            }
            oled.sendMotorStatus(motorsToShow.data(), motorsToShow.size());
        }
    }

    std::printf("[pi_base] Shutting down cleanly...\n");
    motorMonitor.stop();
    imuDriver.stop();
    bms.stop();
    oled.close();
    busCtrl.close();
    std::printf("[pi_base] Exited cleanly.\n");
    return 0;
}
