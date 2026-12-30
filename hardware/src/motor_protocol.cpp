// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#include "hightorque_hw/motor_protocol.h"

#include <unordered_map>

namespace hightorque_hw
{

namespace
{

int16_t limitInt16(int32_t data)
{
    if (data >= 32700)
    {
        return static_cast<int16_t>(32700);
    }
    if (data <= -32700)
    {
        return static_cast<int16_t>(-32700);
    }
    return static_cast<int16_t>(data);
}

float pidScale(float inData, MotorType type)
{
    switch (type)
    {
        case MotorType::M3536_32:   return inData / 0.004581f;
        case MotorType::M5046_20:   return inData / 0.5330f;
        case MotorType::M4538_19:   return inData / 0.4938f;
        case MotorType::M5047_36:   return inData / 0.4938f;
        case MotorType::M5047_09:   return inData / 0.5470f;
        case MotorType::M4438_30:   return inData / 0.5256f;
        case MotorType::M4438_32:   return inData / 0.5584f;
        case MotorType::M5047_36_2: return inData / 0.8030f;
        case MotorType::M6056_36:   return inData / 0.6770f;
        case MotorType::M7256_35:   return inData / 0.00677f;
        case MotorType::M60SG_35:
        case MotorType::M60BM_35:   return inData / 0.7942f;
        case MotorType::M5043_20:   return inData / 0.9660f;
        case MotorType::MGeneral:   return inData / 0.5000f;
        default:                    return 0.0f;
    }
}

} // namespace

MotorType parseMotorType(const std::string& typeStr)
{
    static const std::unordered_map<std::string, MotorType> kMap = {
        {"NULL",      MotorType::Null},
        {"3536_32",   MotorType::M3536_32},
        {"4538_19",   MotorType::M4538_19},
        {"5046_20",   MotorType::M5046_20},
        {"5047_9",    MotorType::M5047_09},
        {"5047_36",   MotorType::M5047_36},
        {"4438_30",   MotorType::M4438_30},
        {"4438_32",   MotorType::M4438_32},
        {"6056_36",   MotorType::M6056_36},
        {"5043_20",   MotorType::M5043_20},
        {"7256_35",   MotorType::M7256_35},
        {"60SG_35",   MotorType::M60SG_35},
        {"60BM_35",   MotorType::M60BM_35},
        {"5047_36_2", MotorType::M5047_36_2},
        {"General",   MotorType::MGeneral},
    };
    auto it = kMap.find(typeStr);
    return (it != kMap.end()) ? it->second : MotorType::Null;
}

int16_t posFloatToInt(float rad)
{
    return static_cast<int16_t>(rad / kMy2Pi * 10000.0f);
}

int16_t velFloatToInt(float radPerSec)
{
    return static_cast<int16_t>(radPerSec / kMy2Pi * 4000.0f);
}

int16_t tqeFloatToInt(float torqueNm, MotorType type)
{
    switch (type)
    {
        case MotorType::M3536_32:   return static_cast<int16_t>((torqueNm - (-0.105f)) / 0.004581f);
        case MotorType::M5046_20:   return static_cast<int16_t>((torqueNm - (-0.07f)) / 0.005280f);
        case MotorType::M4538_19:   return static_cast<int16_t>((torqueNm - (-0.05f)) / 0.004450f);
        case MotorType::M5047_36:   return static_cast<int16_t>((torqueNm - (-0.03313f)) / 0.004938f);
        case MotorType::M5047_09:   return static_cast<int16_t>((torqueNm - (-0.034809f)) / 0.005330f);
        case MotorType::M4438_30:   return static_cast<int16_t>((torqueNm - (-0.05f)) / 0.005256f);
        case MotorType::M4438_32:   return static_cast<int16_t>((torqueNm - (-0.083f)) / 0.005584f);
        case MotorType::M5047_36_2: return static_cast<int16_t>((torqueNm - (-0.35f)) / 0.008030f);
        case MotorType::M6056_36:   return static_cast<int16_t>((torqueNm - (-0.1f)) / 0.006770f);
        case MotorType::M7256_35:   return static_cast<int16_t>((torqueNm - (-0.244f)) / 0.00677f);
        case MotorType::M60SG_35:
        case MotorType::M60BM_35:   return static_cast<int16_t>((torqueNm - (-0.18f)) / 0.007942f);
        case MotorType::M5043_20:   return static_cast<int16_t>((torqueNm - (-0.115f)) / 0.009660f);
        case MotorType::MGeneral:   return static_cast<int16_t>(torqueNm / 0.005000f);
        default:                    return 0;
    }
}

float tqeIntToFloat(int16_t raw, MotorType type)
{
    switch (type)
    {
        case MotorType::M3536_32:   return raw * 0.004581f - 0.105f;
        case MotorType::M5046_20:   return raw * 0.005280f - 0.07f;
        case MotorType::M4538_19:   return raw * 0.004450f - 0.05f;
        case MotorType::M5047_36:   return raw * 0.004938f - 0.03313f;
        case MotorType::M5047_09:   return raw * 0.005330f - 0.034809f;
        case MotorType::M4438_30:   return raw * 0.005256f - 0.05f;
        case MotorType::M4438_32:   return raw * 0.005584f - 0.083f;
        case MotorType::M5047_36_2: return raw * 0.008030f - 0.35f;
        case MotorType::M6056_36:   return raw * 0.006770f - 0.1f;
        case MotorType::M7256_35:   return raw * 0.00677f - 0.244f;
        case MotorType::M60SG_35:
        case MotorType::M60BM_35:   return raw * 0.007942f - 0.18f;
        case MotorType::M5043_20:   return raw * 0.009660f - 0.115f;
        case MotorType::MGeneral:   return raw * 0.005000f;
        default:                    return 0.0f;
    }
}

int16_t kpFloatToInt(float kp, MotorType type)
{
    const float scaled = pidScale(kp, type);
    return limitInt16(static_cast<int32_t>(scaled * 10.0f * kMy2Pi));
}

int16_t kdFloatToInt(float kd, MotorType type)
{
    const float scaled = pidScale(kd, type);
    return limitInt16(static_cast<int32_t>(scaled * 10.0f * kMy2Pi));
}

float posIntToFloat(int16_t raw)
{
    return static_cast<float>(raw) * kMy2Pi / 10000.0f;
}

float velIntToFloat(int16_t raw)
{
    return static_cast<float>(raw) * kMy2Pi / 4000.0f;
}

} // namespace hightorque_hw
