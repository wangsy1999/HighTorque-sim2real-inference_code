#pragma once

#include "hightorque_hw/power_bms.h"
#include "hightorque_hw/yesense_imu.h"
#include "pi_common/udp_transport.h"

#include <cmath>
#include <cstdint>
#include <sstream>
#include <string>
#include <vector>

namespace pi_common
{

#pragma pack(push, 1)
struct ImuUdpPacket
{
    uint32_t magic{0x494D5531}; // "IMU1"
    double timestampSec{0.0};
    double qw{1.0}, qx{0.0}, qy{0.0}, qz{0.0};
    double rollRad{0.0}, pitchRad{0.0}, yawRad{0.0};
    double gxRadS{0.0}, gyRadS{0.0}, gzRadS{0.0};
    double axMS2{0.0}, ayMS2{0.0}, azMS2{9.81};
};
#pragma pack(pop)

class MonitorPublisher
{
public:
    bool init(const std::string& host = "127.0.0.1", uint16_t port = kDefaultMonitorUdpPort)
    {
        return sender_.init(host, port);
    }

    void publishState(const std::vector<double>& q,
                      const std::vector<double>& dq,
                      const std::vector<double>& tau) const
    {
        std::ostringstream oss;
        oss << "{\"type\":\"state\",\"q\":";
        appendArray(oss, q);
        oss << ",\"dq\":";
        appendArray(oss, dq);
        oss << ",\"tau\":";
        appendArray(oss, tau);
        oss << "}";
        sender_.sendText(oss.str());
    }

    void publishTarget(const std::vector<double>& q, const std::string& stateName, bool dryRun) const
    {
        std::ostringstream oss;
        oss << "{\"type\":\"" << (dryRun ? "dry_target" : "target")
            << "\",\"state\":\"" << stateName << "\",\"q\":";
        appendArray(oss, q);
        oss << "}";
        sender_.sendText(oss.str());
    }

    void publishEnable(bool outputEnabled,
                       const std::string& stateName,
                       double vx,
                       double vy,
                       double dyaw) const
    {
        std::ostringstream oss;
        oss << "{\"type\":\"enable\",\"enabled\":" << (outputEnabled ? "true" : "false")
            << ",\"state\":\"" << stateName << "\",\"cmd_vel\":["
            << safeNum(vx) << "," << safeNum(vy) << "," << safeNum(dyaw) << "]}";
        sender_.sendText(oss.str());
    }

    void publishImu(const hightorque_hw::ImuSample& imu) const
    {
        std::ostringstream oss;
        oss << "{\"type\":\"imu\",\"quat\":["
            << safeNum(imu.qw) << "," << safeNum(imu.qx) << ","
            << safeNum(imu.qy) << "," << safeNum(imu.qz) << "],\"gyro\":["
            << safeNum(imu.gxRadS) << "," << safeNum(imu.gyRadS) << ","
            << safeNum(imu.gzRadS) << "],\"accel\":["
            << safeNum(imu.axMS2) << "," << safeNum(imu.ayMS2) << ","
            << safeNum(imu.azMS2) << "]}";
        sender_.sendText(oss.str());
    }

    void publishBattery(const hightorque_hw::PowerBmsState& bms) const
    {
        std::ostringstream oss;
        oss << "{\"type\":\"battery\",\"voltage\":" << safeNum(bms.voltageV)
            << ",\"current\":" << safeNum(bms.currentA)
            << ",\"temp\":" << safeNum(bms.temperatureC)
            << ",\"error\":" << static_cast<int>(bms.bmsError) << "}";
        sender_.sendText(oss.str());
    }

private:
    static double safeNum(double v) { return std::isfinite(v) ? v : 0.0; }

    static void appendArray(std::ostringstream& oss, const std::vector<double>& vals)
    {
        oss << "[";
        for (size_t i = 0; i < vals.size(); ++i)
        {
            if (i > 0) oss << ",";
            oss << safeNum(vals[i]);
        }
        oss << "]";
    }

    UdpSender sender_;
};

} // namespace pi_common
