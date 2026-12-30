// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#ifndef HIGHTORQUE_RL_INFERENCE_HARDWARE_MOTOR_PROTOCOL_H
#define HIGHTORQUE_RL_INFERENCE_HARDWARE_MOTOR_PROTOCOL_H

#include <cstdint>
#include <string>

namespace hightorque_hw
{

constexpr float kMy2Pi = 6.28318530717f;
constexpr int kCdcTrMessageDataLen = 256;
constexpr int kPortMotorNumMax = 30;

enum CdcMode : uint8_t
{
    MODE_RESET_ZERO         = 0x01,
    MODE_CONF_WRITE         = 0x02,
    MODE_STOP               = 0x03,
    MODE_BRAKE              = 0x04,
    MODE_SET_NUM            = 0x05,
    MODE_MOTOR_STATE        = 0x06,
    MODE_CONF_LOAD          = 0x07,
    MODE_RESET              = 0x08,
    MODE_RUNZERO            = 0x09,
    MODE_MOTOR_STATE2       = 0x0A,
    MODE_MOTOR_VERSION      = 0x0B,
    MODE_FUN_V              = 0x0C,
    MODE_BOOTLOADER         = 0x0D,
    MODE_FDCAN_RESET        = 0x0E,
    MODE_POSITION           = 0x80,
    MODE_VELOCITY           = 0x81,
    MODE_TORQUE             = 0x82,
    MODE_POS_VEL_TQE        = 0x90,
    MODE_POS_VEL_TQE_KP_KD  = 0x93,
    MODE_POS_VEL_KP_KD      = 0x9E,
    MODE_POS_VEL_TQE_KP_KD2 = 0xB0,
};

enum FunVersion : uint8_t
{
    FUN_V1 = 1,
    FUN_V2 = 2,
    FUN_V3 = 3,
    FUN_V4 = 4,
    FUN_V5 = 5,
};

enum class MotorType
{
    Null = 0,
    M3536_32,
    M4538_19,
    M5046_20,
    M5047_09,
    M5047_36,
    M4438_30,
    M4438_32,
    M6056_36,
    M5043_20,
    M7256_35,
    M60SG_35,
    M60BM_35,
    M5047_36_2,
    MGeneral,
};

#pragma pack(push, 1)
struct MotorPosVelTqeRpd
{
    int16_t pos;
    int16_t val;
    int16_t tqe;
    int16_t rkp;
    int16_t rkd;
};

struct CdcRxMotorState
{
    uint8_t id;
    int16_t pos;
    int16_t val;
    int16_t tqe;
};

struct CdcRxMotorState2
{
    uint8_t id;
    uint8_t mode;
    uint8_t fault;
    int16_t pos;
    int16_t val;
    int16_t tqe;
};

struct CdcRxMotorVersion
{
    uint8_t id;
    uint8_t major;
    uint8_t minor;
    uint8_t patch;
};

struct CdcTrMessageHeadData
{
    uint8_t head;
    uint8_t cmd;
    uint16_t len;
    uint8_t crc8;
    uint16_t crc16;
};

union CdcTrMessageHead
{
    CdcTrMessageHeadData s;
    uint8_t data[sizeof(CdcTrMessageHeadData)];
};

union CdcTrMessageData
{
    int16_t velocity[kCdcTrMessageDataLen / sizeof(int16_t)];
    MotorPosVelTqeRpd pos_val_tqe_rpd[kCdcTrMessageDataLen / sizeof(MotorPosVelTqeRpd)];
    CdcRxMotorState motor_state[kCdcTrMessageDataLen / sizeof(CdcRxMotorState)];
    CdcRxMotorState2 motor_state2[kCdcTrMessageDataLen / sizeof(CdcRxMotorState2)];
    CdcRxMotorVersion motor_version[kCdcTrMessageDataLen / sizeof(CdcRxMotorVersion)];
    uint8_t data[kCdcTrMessageDataLen];
};

struct CdcTrMessage
{
    CdcTrMessageHead head;
    CdcTrMessageData data;
};
#pragma pack(pop)

struct MotorState
{
    double time{0.0};
    uint8_t id{0};
    uint8_t mode{0};
    uint8_t fault{0};
    float position{999.0f};
    float velocity{0.0f};
    float torque{0.0f};
};

// Pure protocol conversion helpers (exposed for unit testing).
MotorType parseMotorType(const std::string& typeStr);
int16_t posFloatToInt(float rad);
int16_t velFloatToInt(float radPerSec);
int16_t tqeFloatToInt(float torqueNm, MotorType type);
int16_t kpFloatToInt(float kp, MotorType type);
int16_t kdFloatToInt(float kd, MotorType type);
float posIntToFloat(int16_t raw);
float velIntToFloat(int16_t raw);
float tqeIntToFloat(int16_t raw, MotorType type);

} // namespace hightorque_hw

#endif // HIGHTORQUE_RL_INFERENCE_HARDWARE_MOTOR_PROTOCOL_H
