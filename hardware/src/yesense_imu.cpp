// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#include "hightorque_hw/yesense_imu.h"
#include "pi_common/sys_utils.h"

#include <cmath>
#include <cstdio>

namespace hightorque_hw
{

namespace
{

constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
constexpr float kSensorFactor = 1e-6f;

int32_t readLeInt32(const uint8_t* buf, size_t offset)
{
    uint32_t u = static_cast<uint32_t>(buf[offset]) |
                 (static_cast<uint32_t>(buf[offset + 1]) << 8) |
                 (static_cast<uint32_t>(buf[offset + 2]) << 16) |
                 (static_cast<uint32_t>(buf[offset + 3]) << 24);
    return static_cast<int32_t>(u);
}

// Matches ROS tf::createQuaternionMsgFromRollPitchYaw(roll, pitch, yaw) (ZYX intrinsic).
void rpyToQuat(double roll, double pitch, double yaw, double& qw, double& qx, double& qy, double& qz)
{
    const double cr = std::cos(roll * 0.5);
    const double sr = std::sin(roll * 0.5);
    const double cp = std::cos(pitch * 0.5);
    const double sp = std::sin(pitch * 0.5);
    const double cy = std::cos(yaw * 0.5);
    const double sy = std::sin(yaw * 0.5);

    qw = cr * cp * cy + sr * sp * sy;
    qx = sr * cp * cy - cr * sp * sy;
    qy = cr * sp * cy + sr * cp * sy;
    qz = cr * cp * sy - sr * sp * cy;
}

} // namespace

void YesenseParser::reset()
{
    state_ = HEADER1;
    ck1_ = 0;
    ck2_ = 0;
    payloadLen_ = 0;
    payloadPos_ = 0;
}

void YesenseParser::feed(const uint8_t* data, size_t len, const Callback& cb)
{
    for (size_t i = 0; i < len; ++i)
    {
        const uint8_t b = data[i];
        switch (state_)
        {
            case HEADER1:
                if (b == 0x59) state_ = HEADER2;
                break;

            case HEADER2:
                if (b == 0x53)
                {
                    ck1_ = 0;
                    ck2_ = 0;
                    payloadPos_ = 0;
                    state_ = TID_L;
                }
                else
                {
                    state_ = (b == 0x59) ? HEADER2 : HEADER1;
                }
                break;

            case TID_L:
                ck1_ = static_cast<uint8_t>(ck1_ + b);
                ck2_ = static_cast<uint8_t>(ck2_ + ck1_);
                state_ = TID_H;
                break;

            case TID_H:
                ck1_ = static_cast<uint8_t>(ck1_ + b);
                ck2_ = static_cast<uint8_t>(ck2_ + ck1_);
                state_ = LENGTH;
                break;

            case LENGTH:
                ck1_ = static_cast<uint8_t>(ck1_ + b);
                ck2_ = static_cast<uint8_t>(ck2_ + ck1_);
                payloadLen_ = b;
                payloadPos_ = 0;
                state_ = (payloadLen_ > 0) ? PAYLOAD : HEADER1;
                break;

            case PAYLOAD:
                ck1_ = static_cast<uint8_t>(ck1_ + b);
                ck2_ = static_cast<uint8_t>(ck2_ + ck1_);
                payload_[payloadPos_++] = b;
                if (payloadPos_ >= payloadLen_)
                {
                    state_ = CK1;
                }
                break;

            case CK1:
                if (b == ck1_)
                {
                    state_ = CK2;
                }
                else
                {
                    reset();
                }
                break;

            case CK2:
                if (b == ck2_)
                {
                    parsePayloadAndEmit(cb);
                }
                reset();
                break;
        }
    }
}

void YesenseParser::parsePayloadAndEmit(const Callback& cb)
{
    size_t pos = 0;
    while (pos + 2 <= payloadLen_)
    {
        const uint8_t id = payload_[pos];
        const uint8_t dlen = payload_[pos + 1];
        if (pos + 2 + dlen > payloadLen_)
        {
            break;
        }
        const uint8_t* val = payload_ + pos + 2;
        switch (id)
        {
            case 0x10: // ACCEL_ID (12 bytes, m/s^2 * 1e-6)
                if (dlen == 12)
                {
                    accelX_ = readLeInt32(val, 0) * kSensorFactor;
                    accelY_ = readLeInt32(val, 4) * kSensorFactor;
                    accelZ_ = readLeInt32(val, 8) * kSensorFactor;
                }
                break;

            case 0x20: // ANGLE_ID (gyroscope, 12 bytes, deg/s * 1e-6)
                if (dlen == 12)
                {
                    gyroDegX_ = readLeInt32(val, 0) * kSensorFactor;
                    gyroDegY_ = readLeInt32(val, 4) * kSensorFactor;
                    gyroDegZ_ = readLeInt32(val, 8) * kSensorFactor;
                }
                break;

            case 0x40: // EULER_ID (12 bytes: pitch, roll, yaw in deg * 1e-6)
                if (dlen == 12)
                {
                    pitchDeg_ = readLeInt32(val, 0) * kSensorFactor;
                    rollDeg_  = readLeInt32(val, 4) * kSensorFactor;
                    yawDeg_   = readLeInt32(val, 8) * kSensorFactor;
                    hasEuler_ = true;
                }
                break;

            case 0x41: // QUATERNION_ID (16 bytes: q0=w, q1=x, q2=y, q3=z * 1e-6)
                if (dlen == 16)
                {
                    q0_ = readLeInt32(val, 0) * kSensorFactor;
                    q1_ = readLeInt32(val, 4) * kSensorFactor;
                    q2_ = readLeInt32(val, 8) * kSensorFactor;
                    q3_ = readLeInt32(val, 12) * kSensorFactor;
                    hasQuat_ = true;
                }
                break;

            default:
                break;
        }
        pos += 2 + dlen;
    }

    ImuSample sample;
    sample.timestampSec = pi_common::monotonicNowSec();
    sample.rollRad = rollDeg_ * kDegToRad;
    sample.pitchRad = pitchDeg_ * kDegToRad;
    sample.yawRad = yawDeg_ * kDegToRad;

    if (hasEuler_)
    {
        // Matches upstream yesense_driver.cpp: build quaternion from roll/pitch/yaw
        rpyToQuat(sample.rollRad, sample.pitchRad, sample.yawRad,
                  sample.qw, sample.qx, sample.qy, sample.qz);
    }
    else if (hasQuat_)
    {
        sample.qw = q0_;
        sample.qx = q1_;
        sample.qy = q2_;
        sample.qz = q3_;
    }

    sample.gxRadS = gyroDegX_ * kDegToRad;
    sample.gyRadS = gyroDegY_ * kDegToRad;
    sample.gzRadS = gyroDegZ_ * kDegToRad;
    sample.axMS2 = accelX_;
    sample.ayMS2 = accelY_;
    sample.azMS2 = accelZ_;
    sample.valid = (hasEuler_ || hasQuat_);

    if (sample.valid && cb)
    {
        cb(sample);
    }
}

YesenseImuDriver::~YesenseImuDriver()
{
    stop();
}

bool YesenseImuDriver::start(const std::string& device,
                             uint32_t baudrate,
                             Callback onSample,
                             std::string* errOut)
{
    stop();
    if (!serial_.open(device, baudrate, errOut))
    {
        return false;
    }
    parser_.reset();
    callback_ = std::move(onSample);
    running_.store(true);
    thread_ = std::thread(&YesenseImuDriver::readLoop, this);
    std::printf("[yesense_imu] Opened %s @ %u baud\n", device.c_str(), baudrate);
    return true;
}

void YesenseImuDriver::stop()
{
    running_.store(false);
    if (thread_.joinable())
    {
        thread_.join();
    }
    serial_.close();
}

bool YesenseImuDriver::getLatest(ImuSample& out) const
{
    std::lock_guard<std::mutex> lk(sampleMutex_);
    if (!latest_.valid)
    {
        return false;
    }
    out = latest_;
    return true;
}

void YesenseImuDriver::readLoop()
{
    uint8_t buf[512];
    auto onParsed = [this](const ImuSample& sample) {
        {
            std::lock_guard<std::mutex> lk(sampleMutex_);
            latest_ = sample;
        }
        if (callback_)
        {
            callback_(sample);
        }
    };

    while (running_.load())
    {
        ssize_t n = serial_.readSome(buf, sizeof(buf), 20);
        if (n > 0)
        {
            parser_.feed(buf, static_cast<size_t>(n), onParsed);
        }
        else if (n < 0)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
    }
}

} // namespace hightorque_hw
