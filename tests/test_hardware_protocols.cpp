// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#include "hightorque_hw/crc.h"
#include "hightorque_hw/motor_driver.h"
#include "hightorque_hw/oled_display.h"
#include "hightorque_hw/power_bms.h"
#include "hightorque_hw/yesense_imu.h"
#include "pi_locomotion_policy.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace
{

int g_failures = 0;

#define CHECK(cond, msg)                                                         \
    do                                                                           \
    {                                                                            \
        if (!(cond))                                                             \
        {                                                                        \
            std::fprintf(stderr, "[FAIL] %s:%d: %s\n", __FILE__, __LINE__, msg); \
            ++g_failures;                                                        \
        }                                                                        \
    } while (0)

void testCrcAndMotorScaling()
{
    const uint8_t sample[3] = {0x0A, 0x01, 0x00};
    const uint8_t c8 = hightorque_hw::getCrc8CheckSum(sample, 3, 0xFF);
    const uint16_t c16 = hightorque_hw::crcCcitt(0xFFFF, sample, 3);
    CHECK(c8 != 0xFF, "CRC8 must transform input");
    CHECK(c16 != 0xFFFF, "CRC16-CCITT must transform input");

    const float rad = 0.65f;
    const int16_t posRaw = hightorque_hw::posFloatToInt(rad);
    CHECK(std::abs(hightorque_hw::posIntToFloat(posRaw) - rad) < 1e-3f, "pos roundtrip");

    const float vel = -2.5f;
    const int16_t velRaw = hightorque_hw::velFloatToInt(vel);
    CHECK(std::abs(hightorque_hw::velIntToFloat(velRaw) - vel) < 2e-3f, "vel roundtrip");

    const float tau = 3.2f;
    const int16_t tqeRaw = hightorque_hw::tqeFloatToInt(tau, hightorque_hw::MotorType::M5047_36_2);
    CHECK(std::abs(hightorque_hw::tqeIntToFloat(tqeRaw, hightorque_hw::MotorType::M5047_36_2) - tau) < 0.02f,
          "5047_36_2 torque roundtrip");

    const int16_t kpRaw = hightorque_hw::kpFloatToInt(50.0f, hightorque_hw::MotorType::M5047_36_2);
    CHECK(kpRaw > 3800 && kpRaw < 4000, "5047_36_2 kp=50 raw int16 range");

    hightorque_hw::CdcTrMessage tx{};
    std::mutex txMutex;
    hightorque_hw::MotorHandle mh(
        3, 3, 1, 1, "L_calf", hightorque_hw::MotorType::M5047_36_2,
        false, 5.0f, -5.0f, false, 5.0f, -3.0f, &tx, &txMutex, 6);
    mh.setPosVelTqeKpKd(0.65f, 0.0f, 0.0f, 50.0f, 1.0f);
    CHECK(tx.head.s.head == 0xF7, "MIT frame head 0xF7");
    CHECK(tx.head.s.cmd == hightorque_hw::MODE_POS_VEL_TQE_KP_KD, "MIT frame cmd 0x93");
    CHECK(tx.head.s.len == 6 * sizeof(hightorque_hw::MotorPosVelTqeRpd), "MIT frame len = 60");
    CHECK(tx.data.pos_val_tqe_rpd[2].pos == posRaw, "Motor id=3 writes slot[2]");
    CHECK(tx.data.pos_val_tqe_rpd[0].pos == static_cast<int16_t>(0x8000), "Unwritten slot keeps 0x8000");

    // Regression: M3536_32 / M7256_35 pidScale must not be 100x too large.
    const int16_t headKp = hightorque_hw::kpFloatToInt(6.0f, hightorque_hw::MotorType::M3536_32);
    const int16_t headKd = hightorque_hw::kdFloatToInt(0.6f, hightorque_hw::MotorType::M3536_32);
    CHECK(headKp > 700 && headKp < 950, "M3536_32 kp=6.0 scales to ~823 (not saturated 32700)");
    CHECK(headKd > 60 && headKd < 100, "M3536_32 kd=0.6 scales to ~82 (not 8230)");
    const int16_t m7256Kp = hightorque_hw::kpFloatToInt(6.0f, hightorque_hw::MotorType::M7256_35);
    CHECK(m7256Kp > 450 && m7256Kp < 650, "M7256_35 kp=6.0 scales to ~557");
}

void testHardwareYamlLoading()
{
    hightorque_hw::RobotHardwareConfig cfg;
    std::string err;
    const std::string yamlPath = "hardware/config/22dof_pi_plus_params.yaml";
    bool ok = hightorque_hw::RobotHardwareConfig::loadFromYaml(yamlPath, cfg, &err);
    CHECK(ok, ("loadFromYaml failed: " + err).c_str());
    if (ok)
    {
        CHECK(cfg.baudrate == 4000000, "baudrate == 4000000");
        CHECK(cfg.canboards.size() == 1, "1 CANboard");
        CHECK(cfg.canboards[0].ports.size() == 5, "5 CANports");
        CHECK(cfg.canboards[0].ports[0].motors.size() == 6, "CANport 1 has 6 motors");
        CHECK(cfg.canboards[0].ports[1].motors.size() == 6, "CANport 2 has 6 motors");
        CHECK(cfg.canboards[0].ports[2].motors.size() == 4, "CANport 3 has 4 motors");
        CHECK(cfg.canboards[0].ports[3].motors.size() == 4, "CANport 4 has 4 motors");
        CHECK(cfg.canboards[0].ports[4].motors.size() == 2, "CANport 5 has 2 motors");
        CHECK(cfg.canboards[0].ports[0].motors[0].type == "5047_36_2", "CANport 1 motor1 type 5047_36_2");
        CHECK(cfg.canboards[0].ports[2].motors[0].type == "4438_30", "CANport 3 motor1 type 4438_30");
        CHECK(cfg.canboards[0].ports[4].motors[0].type == "3536_32", "CANport 5 motor1 type 3536_32");
    }
}

void testYesenseParser()
{
    auto appendLe32 = [](std::vector<uint8_t>& out, int32_t v) {
        out.push_back(static_cast<uint8_t>(v & 0xFF));
        out.push_back(static_cast<uint8_t>((v >> 8) & 0xFF));
        out.push_back(static_cast<uint8_t>((v >> 16) & 0xFF));
        out.push_back(static_cast<uint8_t>((v >> 24) & 0xFF));
    };

    std::vector<uint8_t> payload;
    payload.push_back(0x10); payload.push_back(12);
    appendLe32(payload, 0); appendLe32(payload, 0); appendLe32(payload, 9810000);
    payload.push_back(0x20); payload.push_back(12);
    appendLe32(payload, 18000000); appendLe32(payload, -9000000); appendLe32(payload, 36000000);
    payload.push_back(0x40); payload.push_back(12);
    appendLe32(payload, 90000000); appendLe32(payload, 0); appendLe32(payload, 0);

    std::vector<uint8_t> frame = {0x59, 0x53, 0x01, 0x00, static_cast<uint8_t>(payload.size())};
    frame.insert(frame.end(), payload.begin(), payload.end());

    uint8_t ck1 = 0, ck2 = 0;
    for (size_t i = 2; i < frame.size(); ++i)
    {
        ck1 = static_cast<uint8_t>(ck1 + frame[i]);
        ck2 = static_cast<uint8_t>(ck2 + ck1);
    }
    frame.push_back(ck1);
    frame.push_back(ck2);

    hightorque_hw::YesenseParser parser;
    hightorque_hw::ImuSample got;
    int count = 0;
    parser.feed(frame.data(), frame.size(), [&](const hightorque_hw::ImuSample& s) {
        got = s;
        ++count;
    });

    CHECK(count == 1 && got.valid, "YesenseParser emitted 1 valid frame");
    CHECK(std::abs(got.azMS2 - 9.81) < 1e-3, "Yesense accel_z == 9.81");
    CHECK(std::abs(got.gxRadS - (18.0 * M_PI / 180.0)) < 1e-4, "Yesense gyro_x deg->rad");
    CHECK(std::abs(got.pitchRad - (M_PI / 2.0)) < 1e-4, "Yesense pitch == +90 deg");
    CHECK(std::abs(got.qw - std::sqrt(0.5)) < 1e-4 && std::abs(got.qy - std::sqrt(0.5)) < 1e-4,
          "Yesense RPY->quat matches +90 deg pitch");
}

void testPowerBmsAndOled()
{
    const uint32_t bmsId = (0x06u << 7) | (0x01u << 1);
    const int16_t v = 2520, c = -150, t = 3150;
    uint8_t data[6];
    std::memcpy(data + 0, &v, 2);
    std::memcpy(data + 2, &c, 2);
    std::memcpy(data + 4, &t, 2);

    hightorque_hw::PowerBmsState bms;
    CHECK(hightorque_hw::decodePowerCanFrame(bmsId, data, 6, bms), "Decode BMS CAN frame");
    CHECK(std::abs(bms.voltageV - 25.20f) < 1e-3f, "BMS voltage 25.20V");
    CHECK(std::abs(bms.currentA - (-1.50f)) < 1e-3f, "BMS current -1.50A");
    CHECK(std::abs(bms.temperatureC - 31.50f) < 1e-3f, "BMS temp 31.50C");

    const auto oledPkt = hightorque_hw::OledDisplay::buildBatteryFrame(25.20f);
    CHECK(oledPkt.size() == 11, "OLED battery packet length 11");
    CHECK(oledPkt[0] == 0xA5 && oledPkt[1] == 0x5A && oledPkt[2] == 5 && oledPkt[3] == 0x13,
          "OLED battery header");
    CHECK(oledPkt[8] == 0x66 && oledPkt[9] == 0x47 && oledPkt[10] == 0x74, "OLED battery tail");

    CHECK(std::string(pi_locomotion::policyStateToString(pi_locomotion::PolicyState::IDLE)) == "IDLE",
          "PolicyState::IDLE string");
}

void testGroupedJsonPolicyConfig()
{
    auto cfg = pi_locomotion::PolicyConfig::loadFromFile("apps/locomotion/config/pi_locomotion.json");
    CHECK(cfg.numActions == 20 && cfg.numSingleObs == 69 && cfg.frameStack == 5 && cfg.totalObsDim() == 345,
          "PolicyConfig 69x5=345");
    CHECK(cfg.historyOrder == "time" && cfg.historyBackfill && !cfg.useGaitPhase,
          "PolicyConfig time-order without gait_phase settings");
    CHECK(std::abs(cfg.rbtAngVelScale - 1.0) < 1e-9 && std::abs(cfg.rbtLinVelScale - 1.0) < 1e-9,
          "Grouped observations scales parsed");
    CHECK(std::abs(cfg.actionScale - 0.25) < 1e-9 && std::abs(cfg.cmdVelXMax - 0.50) < 1e-9,
          "Grouped action & velocity command ranges parsed");
    CHECK(std::abs(cfg.kp[0] - 80.0) < 1e-9 && std::abs(cfg.kp[4] - 60.0) < 1e-9 && std::abs(cfg.kp[6] - 30.0) < 1e-9,
          "Stiffness/damping arrays parsed");
    CHECK(cfg.policyPath.find("apps/locomotion/models/pi_plus_amp_placeholder.rknn") != std::string::npos,
          "Relative policy_path resolved against JSON directory");

    bool threwOnMissing = false;
    try { (void)pi_locomotion::PolicyConfig::loadFromFile("/nonexistent/pi_locomotion.json"); }
    catch (const std::exception&) { threwOnMissing = true; }
    CHECK(threwOnMissing, "Missing config file must throw (no silent fallback)");
}

} // namespace

int main()
{
    testCrcAndMotorScaling();
    testHardwareYamlLoading();
    testYesenseParser();
    testPowerBmsAndOled();
    testGroupedJsonPolicyConfig();

    if (g_failures == 0)
    {
        std::printf("ALL HARDWARE PROTOCOL & POLICY CONFIG TESTS PASSED!\n");
        return 0;
    }
    std::fprintf(stderr, "%d test(s) FAILED!\n", g_failures);
    return 1;
}
