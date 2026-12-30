// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#ifndef HIGHTORQUE_RL_INFERENCE_HARDWARE_YESENSE_IMU_H
#define HIGHTORQUE_RL_INFERENCE_HARDWARE_YESENSE_IMU_H

#include "hightorque_hw/serial_port.h"

#include <atomic>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <thread>

namespace hightorque_hw
{

struct ImuSample
{
    double timestampSec{0.0};
    double qw{1.0};
    double qx{0.0};
    double qy{0.0};
    double qz{0.0};
    double rollRad{0.0};
    double pitchRad{0.0};
    double yawRad{0.0};
    double gxRadS{0.0};
    double gyRadS{0.0};
    double gzRadS{0.0};
    double axMS2{0.0};
    double ayMS2{0.0};
    double azMS2{9.81};
    bool valid{false};
};

/**
 * @brief Byte-stream parser for the Yesense binary IMU protocol (0x59 0x53 frames).
 *        Exposed separately so it can be unit-tested offline without hardware.
 */
class YesenseParser
{
public:
    using Callback = std::function<void(const ImuSample&)>;

    void reset();
    void feed(const uint8_t* data, size_t len, const Callback& cb);

private:
    enum State
    {
        HEADER1 = 0,
        HEADER2 = 1,
        TID_L   = 2,
        TID_H   = 3,
        LENGTH  = 4,
        PAYLOAD = 5,
        CK1     = 6,
        CK2     = 7,
    };

    void parsePayloadAndEmit(const Callback& cb);

    State state_{HEADER1};
    uint8_t ck1_{0};
    uint8_t ck2_{0};
    uint8_t payloadLen_{0};
    uint8_t payloadPos_{0};
    uint8_t payload_[256]{};

    // Latest parsed physical values across TLVs in a frame
    float accelX_{0.0f}, accelY_{0.0f}, accelZ_{0.0f};
    float gyroDegX_{0.0f}, gyroDegY_{0.0f}, gyroDegZ_{0.0f};
    float rollDeg_{0.0f}, pitchDeg_{0.0f}, yawDeg_{0.0f};
    float q0_{1.0f}, q1_{0.0f}, q2_{0.0f}, q3_{0.0f};
    bool hasEuler_{false};
    bool hasQuat_{false};
};

/**
 * @brief Native ROS-free Yesense serial IMU reader (default /dev/ttyS7 @ 460800).
 */
class YesenseImuDriver
{
public:
    using Callback = std::function<void(const ImuSample&)>;

    YesenseImuDriver() = default;
    ~YesenseImuDriver();

    YesenseImuDriver(const YesenseImuDriver&) = delete;
    YesenseImuDriver& operator=(const YesenseImuDriver&) = delete;

    bool start(const std::string& device = "/dev/ttyS7",
               uint32_t baudrate = 460800,
               Callback onSample = nullptr,
               std::string* errOut = nullptr);
    void stop();

    bool getLatest(ImuSample& out) const;
    bool isRunning() const { return running_.load(); }

private:
    void readLoop();

    SerialPort serial_;
    YesenseParser parser_;
    Callback callback_;
    std::atomic<bool> running_{false};
    std::thread thread_;

    mutable std::mutex sampleMutex_;
    ImuSample latest_;
};

} // namespace hightorque_hw

#endif // HIGHTORQUE_RL_INFERENCE_HARDWARE_YESENSE_IMU_H
