#include "hightorque_rl_inference/hardware/motor_driver.h"
#include "hightorque_rl_inference/hardware/crc.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <unordered_map>
#include <yaml-cpp/yaml.h>

namespace hightorque_hw
{

namespace
{

constexpr uint16_t combineVersion(uint8_t major, uint8_t minor, uint8_t patch)
{
    return static_cast<uint16_t>((static_cast<uint16_t>(major) << 12) |
                                 (static_cast<uint16_t>(minor) << 4) |
                                 static_cast<uint16_t>(patch));
}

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

MotorHandle::MotorHandle(int id,
                         int num,
                         int canportId,
                         int canboardId,
                         const std::string& name,
                         MotorType type,
                         bool posLimitEnable,
                         float posUpper,
                         float posLower,
                         bool torLimitEnable,
                         float torUpper,
                         float torLower,
                         CdcTrMessage* txMsg,
                         std::mutex* txMutex,
                         int idMax)
    : id_(id),
      num_(num),
      canportId_(canportId),
      canboardId_(canboardId),
      name_(name),
      type_(type),
      posLimitEnable_(posLimitEnable),
      posUpper_(posUpper),
      posLower_(posLower),
      torLimitEnable_(torLimitEnable),
      torUpper_(torUpper),
      torLower_(torLower),
      txMsg_(txMsg),
      txMutex_(txMutex),
      idMax_(idMax)
{
    state_.id = static_cast<uint8_t>(id);
    state_.position = 999.0f;
}

void MotorHandle::setPosVelTqeKpKd(float position, float velocity, float torque, float kp, float kd)
{
    if (!txMsg_ || !txMutex_ || id_ < 1 || id_ > idMax_)
    {
        return;
    }
    std::lock_guard<std::mutex> lk(*txMutex_);
    if (txMsg_->head.s.cmd != MODE_POS_VEL_TQE_KP_KD)
    {
        txMsg_->head.s.head = 0xF7;
        txMsg_->head.s.cmd = MODE_POS_VEL_TQE_KP_KD;
        txMsg_->head.s.len = static_cast<uint16_t>(idMax_ * sizeof(MotorPosVelTqeRpd));
        for (int i = 0; i < idMax_; ++i)
        {
            txMsg_->data.pos_val_tqe_rpd[i].pos = static_cast<int16_t>(0x8000);
            txMsg_->data.pos_val_tqe_rpd[i].val = 0;
            txMsg_->data.pos_val_tqe_rpd[i].tqe = 0;
            txMsg_->data.pos_val_tqe_rpd[i].rkp = 0;
            txMsg_->data.pos_val_tqe_rpd[i].rkd = 0;
        }
    }
    auto& slot = txMsg_->data.pos_val_tqe_rpd[id_ - 1];
    slot.pos = posFloatToInt(position);
    slot.val = velFloatToInt(velocity);
    slot.tqe = tqeFloatToInt(torque, type_);
    slot.rkp = kpFloatToInt(kp, type_);
    slot.rkd = kdFloatToInt(kd, type_);
}

void MotorHandle::setPosVelTqeKpKd2(float position, float velocity, float torque, float kp, float kd)
{
    if (!txMsg_ || !txMutex_ || id_ < 1 || id_ > idMax_)
    {
        return;
    }
    std::lock_guard<std::mutex> lk(*txMutex_);
    if (txMsg_->head.s.cmd != MODE_POS_VEL_TQE_KP_KD2)
    {
        txMsg_->head.s.head = 0xF7;
        txMsg_->head.s.cmd = MODE_POS_VEL_TQE_KP_KD2;
        txMsg_->head.s.len = static_cast<uint16_t>(idMax_ * sizeof(MotorPosVelTqeRpd));
        for (int i = 0; i < idMax_; ++i)
        {
            txMsg_->data.pos_val_tqe_rpd[i].pos = static_cast<int16_t>(0x8000);
            txMsg_->data.pos_val_tqe_rpd[i].val = 0;
            txMsg_->data.pos_val_tqe_rpd[i].tqe = 0;
            txMsg_->data.pos_val_tqe_rpd[i].rkp = 0;
            txMsg_->data.pos_val_tqe_rpd[i].rkd = 0;
        }
    }
    auto& slot = txMsg_->data.pos_val_tqe_rpd[id_ - 1];
    slot.pos = posFloatToInt(position);
    slot.val = velFloatToInt(velocity);
    slot.tqe = tqeFloatToInt(torque, type_);
    slot.rkp = kpFloatToInt(kp, type_);
    slot.rkd = kdFloatToInt(kd, type_);
}

void MotorHandle::setVelocity(float velocity)
{
    if (!txMsg_ || !txMutex_ || id_ < 1 || id_ > idMax_)
    {
        return;
    }
    std::lock_guard<std::mutex> lk(*txMutex_);
    if (txMsg_->head.s.cmd != MODE_VELOCITY)
    {
        txMsg_->head.s.head = 0xF7;
        txMsg_->head.s.cmd = MODE_VELOCITY;
        txMsg_->head.s.len = static_cast<uint16_t>(idMax_ * sizeof(int16_t));
        for (int i = 0; i < idMax_; ++i)
        {
            txMsg_->data.velocity[i] = 0;
        }
    }
    txMsg_->data.velocity[id_ - 1] = velFloatToInt(velocity);
}

void MotorHandle::onFeedback(uint8_t mode, uint8_t fault, int16_t posRaw, int16_t velRaw, int16_t tqeRaw, double nowSec)
{
    const float pos = posIntToFloat(posRaw);
    const float vel = velIntToFloat(velRaw);
    const float tqe = tqeIntToFloat(tqeRaw, type_);

    {
        std::lock_guard<std::mutex> lk(stateMutex_);
        state_.time = nowSec;
        state_.mode = mode;
        state_.fault = fault;
        state_.position = pos;
        state_.velocity = vel;
        state_.torque = tqe;
    }

    if (posLimitEnable_)
    {
        if (pos > posUpper_)
        {
            posLimitFlag_.store(1);
        }
        else if (pos < posLower_)
        {
            posLimitFlag_.store(-1);
        }
    }
    if (torLimitEnable_)
    {
        if (tqe > torUpper_)
        {
            torLimitFlag_.store(1);
        }
        else if (tqe < torLower_)
        {
            torLimitFlag_.store(-1);
        }
    }
}

void MotorHandle::onVersion(const CdcRxMotorVersion& v)
{
    std::lock_guard<std::mutex> lk(stateMutex_);
    version_ = v;
}

MotorState MotorHandle::getState() const
{
    std::lock_guard<std::mutex> lk(stateMutex_);
    return state_;
}

CdcRxMotorVersion MotorHandle::getVersion() const
{
    std::lock_guard<std::mutex> lk(stateMutex_);
    return version_;
}

bool RobotHardwareConfig::loadFromYaml(const std::string& path, RobotHardwareConfig& out, std::string* errOut)
{
    try
    {
        YAML::Node root = YAML::LoadFile(path);
        YAML::Node robot = root["robot"];
        if (!robot)
        {
            if (errOut) *errOut = "Missing top-level 'robot' node in " + path;
            return false;
        }

        out = RobotHardwareConfig{};
        out.robotName = robot["robot_name"].as<std::string>(out.robotName);
        out.serialType = robot["Serial_Type"].as<std::string>(out.serialType);
        if (robot["Seial_baudrate"])
        {
            out.baudrate = robot["Seial_baudrate"].as<uint32_t>(out.baudrate);
        }
        else if (robot["Serial_baudrate"])
        {
            out.baudrate = robot["Serial_baudrate"].as<uint32_t>(out.baudrate);
        }
        out.controlType = robot["control_type"].as<int>(out.controlType);

        const int cbNum = robot["CANboard_num"].as<int>(0);
        YAML::Node cbRoot = robot["CANboard"];
        if (cbNum <= 0 || !cbRoot)
        {
            if (errOut) *errOut = "Missing or invalid CANboard_num/CANboard in " + path;
            return false;
        }

        for (int cb = 1; cb <= cbNum; ++cb)
        {
            const std::string cbKey = "No_" + std::to_string(cb) + "_CANboard";
            YAML::Node cbNode = cbRoot[cbKey];
            if (!cbNode)
            {
                if (errOut) *errOut = "Missing " + cbKey + " in " + path;
                return false;
            }
            const int cpNum = cbNode["CANport_num"].as<int>(0);
            YAML::Node cpRoot = cbNode["CANport"];
            if (cpNum <= 0 || !cpRoot)
            {
                if (errOut) *errOut = "Missing CANport_num/CANport in " + cbKey;
                return false;
            }

            CanBoardYamlConfig cbCfg;
            for (int cp = 1; cp <= cpNum; ++cp)
            {
                const std::string cpKey = "CANport_" + std::to_string(cp);
                YAML::Node cpNode = cpRoot[cpKey];
                if (!cpNode)
                {
                    if (errOut) *errOut = "Missing " + cpKey + " in " + cbKey;
                    return false;
                }
                CanPortYamlConfig cpCfg;
                cpCfg.serialId = cpNode["serial_id"].as<int>(cp);
                const int mNum = cpNode["motor_num"].as<int>(0);
                if (mNum <= 0 || mNum > kPortMotorNumMax)
                {
                    if (errOut) *errOut = "Invalid motor_num in " + cpKey;
                    return false;
                }
                YAML::Node mRoot = cpNode["motor"];
                if (!mRoot)
                {
                    if (errOut) *errOut = "Missing motor map in " + cpKey;
                    return false;
                }
                for (int m = 1; m <= mNum; ++m)
                {
                    const std::string mKey = "motor" + std::to_string(m);
                    YAML::Node mNode = mRoot[mKey];
                    if (!mNode)
                    {
                        if (errOut) *errOut = "Missing " + mKey + " in " + cpKey;
                        return false;
                    }
                    MotorYamlConfig mCfg;
                    mCfg.type = mNode["type"].as<std::string>("5047_36_2");
                    mCfg.id = mNode["id"].as<int>(m);
                    mCfg.name = mNode["name"].as<std::string>(mKey);
                    mCfg.num = mNode["num"].as<int>(m);
                    mCfg.posLimitEnable = mNode["pos_limit_enable"].as<bool>(false);
                    mCfg.posUpper = mNode["pos_upper"].as<float>(5.0f);
                    mCfg.posLower = mNode["pos_lower"].as<float>(-5.0f);
                    mCfg.torLimitEnable = mNode["tor_limit_enable"].as<bool>(false);
                    mCfg.torUpper = mNode["tor_upper"].as<float>(5.0f);
                    mCfg.torLower = mNode["tor_lower"].as<float>(-3.0f);
                    cpCfg.motors.push_back(mCfg);
                }
                cbCfg.ports.push_back(std::move(cpCfg));
            }
            out.canboards.push_back(std::move(cbCfg));
        }
        return true;
    }
    catch (const YAML::Exception& e)
    {
        if (errOut) *errOut = e.what();
        return false;
    }
}

bool MotorRobot::PortChannel::sendTxLocked()
{
    txMsg.head.s.crc8 = getCrc8CheckSum(&txMsg.head.data[1], 3, 0xFF);
    txMsg.head.s.crc16 = crcCcitt(0xFFFF, &txMsg.data.data[0], txMsg.head.s.len);
    const size_t totalBytes = static_cast<size_t>(txMsg.head.s.len) + sizeof(CdcTrMessageHead);
    if (!serial.writeAll(&txMsg.head.s.head, totalBytes))
    {
        serialError.store(true);
        return false;
    }
    return true;
}

bool MotorRobot::PortChannel::sendFrame(uint8_t cmd, const uint8_t* payload, uint16_t len)
{
    std::lock_guard<std::mutex> lk(txMutex);
    txMsg.head.s.head = 0xF7;
    txMsg.head.s.cmd = cmd;
    txMsg.head.s.len = len;
    if (len > 0 && payload)
    {
        std::memcpy(txMsg.data.data, payload, len);
    }
    return sendTxLocked();
}

void MotorRobot::PortChannel::recvLoop()
{
    CdcTrMessageHeadData sof{};
    CdcTrMessageData rxData{};

    while (running.load())
    {
        uint8_t b = 0;
        ssize_t n = serial.readSome(&b, 1, 20);
        if (n < 0)
        {
            serialError.store(true);
            break;
        }
        if (n == 0 || b != 0xF7)
        {
            continue;
        }

        sof.head = b;
        if (!serial.readExact(reinterpret_cast<uint8_t*>(&sof.cmd), 4, 20))
        {
            continue;
        }
        if (sof.crc8 != getCrc8CheckSum(reinterpret_cast<const uint8_t*>(&sof.cmd), 3, 0xFF))
        {
            continue;
        }
        if (sof.len > kCdcTrMessageDataLen)
        {
            continue;
        }
        uint16_t crc16 = 0;
        if (!serial.readExact(reinterpret_cast<uint8_t*>(&crc16), 2, 20))
        {
            continue;
        }
        if (sof.len > 0 && !serial.readExact(rxData.data, sof.len, 20))
        {
            continue;
        }
        if (crc16 != crcCcitt(0xFFFF, rxData.data, sof.len))
        {
            continue;
        }

        const double nowSec = MotorRobot::monotonicSeconds();
        switch (sof.cmd)
        {
            case MODE_SET_NUM:
                if (sof.len >= 4)
                {
                    float v = static_cast<float>(rxData.data[2]) + static_cast<float>(rxData.data[3]) * 0.1f;
                    portVersion.store(v);
                }
                break;

            case MODE_FUN_V:
                if (sof.len >= 1)
                {
                    portFunV.store(rxData.data[0]);
                }
                break;

            case MODE_MOTOR_VERSION:
            {
                const size_t cnt = sof.len / sizeof(CdcRxMotorVersion);
                for (size_t i = 0; i < cnt; ++i)
                {
                    auto it = motorById.find(rxData.motor_version[i].id);
                    if (it != motorById.end())
                    {
                        it->second->onVersion(rxData.motor_version[i]);
                    }
                }
                break;
            }

            case MODE_MOTOR_STATE:
            {
                const size_t cnt = sof.len / sizeof(CdcRxMotorState);
                for (size_t i = 0; i < cnt; ++i)
                {
                    const auto& st = rxData.motor_state[i];
                    auto it = motorById.find(st.id);
                    if (it != motorById.end())
                    {
                        it->second->onFeedback(0, 0, st.pos, st.val, st.tqe, nowSec);
                    }
                }
                break;
            }

            case MODE_MOTOR_STATE2:
            {
                const size_t cnt = sof.len / sizeof(CdcRxMotorState2);
                for (size_t i = 0; i < cnt; ++i)
                {
                    const auto& st = rxData.motor_state2[i];
                    auto it = motorById.find(st.id);
                    if (it != motorById.end())
                    {
                        it->second->onFeedback(st.mode, st.fault, st.pos, st.val, st.tqe, nowSec);
                    }
                }
                break;
            }

            default:
                break;
        }
    }
}

double MotorRobot::monotonicSeconds()
{
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}

int MotorRobot::probeCanBoardPortCount(const std::string& devicePath)
{
    int vid = 0;
    int pid = 0;
    if (!readUsbVidPid(devicePath, vid, pid))
    {
        return -1;
    }
    if (pid == 0xFFFF)
    {
        if (vid == 0xCAF1) return 4;
        if (vid == 0xCAE1) return 7;
    }
    return -1;
}

MotorRobot::~MotorRobot()
{
    shutdown();
}

bool MotorRobot::detectAndInitPorts(const RobotHardwareConfig& cfg, std::string* errOut)
{
    const auto allPorts = listSerialPorts(cfg.serialType);
    std::vector<std::string> boardPorts;
    int boardPortNum = 99;

    for (const auto& port : allPorts)
    {
        const int r = probeCanBoardPortCount(port);
        if (r > 0)
        {
            std::printf("[motor_driver] Detected CANboard port[%zu] = %s (board_ports=%d)\n",
                        boardPorts.size(), port.c_str(), r);
            boardPorts.push_back(port);
            boardPortNum = std::min(boardPortNum, r);
        }
    }

    if (boardPorts.empty())
    {
        if (errOut) *errOut = "No HighTorque STM32 CANboard USB-CDC ports detected under " + cfg.serialType;
        return false;
    }

    const size_t minExpected = static_cast<size_t>(boardPortNum) * cfg.canboards.size();
    if (boardPorts.size() < minExpected)
    {
        if (errOut)
        {
            *errOut = "Detected " + std::to_string(boardPorts.size()) +
                      " CANboard serial ports, expected at least " + std::to_string(minExpected);
        }
        return false;
    }

    for (size_t cbIdx = 0; cbIdx < cfg.canboards.size(); ++cbIdx)
    {
        const auto& cb = cfg.canboards[cbIdx];
        std::vector<int> usedSerialIds;
        for (size_t cpIdx = 0; cpIdx < cb.ports.size(); ++cpIdx)
        {
            const auto& cp = cb.ports[cpIdx];
            if (cp.serialId < 1 || static_cast<size_t>(cp.serialId) > boardPorts.size())
            {
                if (errOut) *errOut = "Invalid serial_id=" + std::to_string(cp.serialId);
                return false;
            }
            if (std::find(usedSerialIds.begin(), usedSerialIds.end(), cp.serialId) != usedSerialIds.end())
            {
                if (errOut) *errOut = "Duplicate serial_id=" + std::to_string(cp.serialId);
                return false;
            }
            usedSerialIds.push_back(cp.serialId);

            auto ch = std::make_unique<PortChannel>();
            ch->canboardId = static_cast<int>(cbIdx + 1);
            ch->canportId = static_cast<int>(cpIdx + 1);
            ch->motorNum = static_cast<int>(cp.motors.size());

            const std::string& devPath = boardPorts[static_cast<size_t>(cp.serialId - 1)];
            std::string serErr;
            if (!ch->serial.open(devPath, cfg.baudrate, &serErr))
            {
                if (errOut) *errOut = serErr;
                return false;
            }

            int idMax = 0;
            for (const auto& m : cp.motors)
            {
                idMax = std::max(idMax, m.id);
            }
            ch->idMax = idMax;

            for (const auto& m : cp.motors)
            {
                MotorType mType = parseMotorType(m.type);
                if (mType == MotorType::Null)
                {
                    if (errOut) *errOut = "Unknown motor type: " + m.type;
                    return false;
                }
                auto handle = std::make_unique<MotorHandle>(
                    m.id, m.num, ch->canportId, ch->canboardId, m.name, mType,
                    m.posLimitEnable, m.posUpper, m.posLower,
                    m.torLimitEnable, m.torUpper, m.torLower,
                    &ch->txMsg, &ch->txMutex, idMax);
                MotorHandle* rawPtr = handle.get();
                ch->motorById[m.id] = rawPtr;
                motors_.push_back(rawPtr);
                ch->motors.push_back(std::move(handle));
            }

            ch->running.store(true);
            ch->recvThread = std::thread(&PortChannel::recvLoop, ch.get());
            ports_.push_back(std::move(ch));
        }
    }
    return true;
}

void MotorRobot::handshakePorts(std::atomic<bool>* externalQuit)
{
    for (auto& ch : ports_)
    {
        const uint8_t mNum = static_cast<uint8_t>(ch->motorNum);
        for (int attempt = 0; attempt < 200; ++attempt)
        {
            if (externalQuit && externalQuit->load())
            {
                return;
            }
            ch->sendFrame(MODE_SET_NUM, &mNum, 1);
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            const float ver = ch->portVersion.load();
            if (ver >= 2.0f)
            {
                slaveVersion_ = ver;
                std::printf("[motor_driver] CANboard(%d) CANport(%d) firmware v%.1f\n",
                            ch->canboardId, ch->canportId, ver);
                break;
            }
        }
    }

    if (slaveVersion_ >= 4.1f)
    {
        std::printf("[motor_driver] Resetting CANboard FDCAN...\n");
        const uint8_t zero = 0;
        for (auto& ch : ports_)
        {
            if (ch->canportId == 1)
            {
                for (int k = 0; k < 3; ++k)
                {
                    ch->sendFrame(MODE_FDCAN_RESET, &zero, 1);
                }
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
}

void MotorRobot::detectMotorVersions(std::atomic<bool>* externalQuit)
{
    const uint8_t broadcast = 0x7F;
    size_t connected = 0;
    for (int t = 0; t < 20; ++t)
    {
        if (externalQuit && externalQuit->load())
        {
            return;
        }
        for (auto& ch : ports_)
        {
            ch->sendFrame(MODE_MOTOR_VERSION, &broadcast, 1);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));

        connected = 0;
        for (MotorHandle* m : motors_)
        {
            if (m->getVersion().major != 0)
            {
                ++connected;
            }
        }
        if (connected == motors_.size())
        {
            break;
        }
    }

    if (connected == motors_.size())
    {
        std::printf("[motor_driver] All %zu motors connected.\n", motors_.size());
    }
    else
    {
        for (MotorHandle* m : motors_)
        {
            if (m->getVersion().major == 0)
            {
                std::fprintf(stderr, "[motor_driver] WARN: CANboard(%d) CANport(%d) id(%d) version not received!\n",
                             m->canboardId(), m->canportId(), m->id());
            }
        }
    }

    uint16_t vOld = 0xFFFF;
    for (size_t i = 0; i < motors_.size(); ++i)
    {
        const auto v = motors_[i]->getVersion();
        std::printf("[motor_driver] motors[%02zu] (%s): id=%02d v%u.%u.%u\n",
                    i, motors_[i]->name().c_str(), v.id, v.major, v.minor, v.patch);
        const uint16_t vCur = combineVersion(v.major, v.minor, v.patch);
        if (vCur != 0 && vCur < vOld)
        {
            vOld = vCur;
        }
        if (v.major == 5)
        {
            motors_[i]->setType(MotorType::MGeneral);
        }
    }

    if (vOld >= combineVersion(4, 4, 6))      funV_ = FUN_V5;
    else if (vOld >= combineVersion(4, 2, 3)) funV_ = FUN_V4;
    else if (vOld >= combineVersion(4, 2, 2)) funV_ = FUN_V3;
    else if (vOld >= combineVersion(4, 2, 0)) funV_ = FUN_V2;
    else                                      funV_ = FUN_V1;

    const uint8_t fvByte = static_cast<uint8_t>(funV_);
    for (auto& ch : ports_)
    {
        for (int attempt = 0; attempt < 50; ++attempt)
        {
            if (externalQuit && externalQuit->load())
            {
                return;
            }
            ch->sendFrame(MODE_FUN_V, &fvByte, 1);
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            if (ch->portFunV.load() == fvByte)
            {
                break;
            }
        }
    }
    std::printf("[motor_driver] Negotiated fun_v = %d\n", static_cast<int>(funV_));
}

void MotorRobot::detectMotorPositions(std::atomic<bool>* externalQuit)
{
    for (int t = 0; t < 500; ++t)
    {
        if (externalQuit && externalQuit->load())
        {
            return;
        }
        sendGetMotorStateCmd();
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        size_t connected = 0;
        for (MotorHandle* m : motors_)
        {
            if (std::abs(m->getState().position) < 900.0f)
            {
                ++connected;
            }
        }
        if (connected == motors_.size())
        {
            std::printf("[motor_driver] All %zu motors responding.\n", motors_.size());
            return;
        }
    }
}

bool MotorRobot::init(const std::string& robotParamYaml,
                      std::atomic<bool>* externalQuit,
                      std::string* errOut)
{
    shutdown();
    shutDown_.store(false);

    if (!RobotHardwareConfig::loadFromYaml(robotParamYaml, hwCfg_, errOut))
    {
        return false;
    }
    std::printf("[motor_driver] Loaded hardware YAML: robot='%s', CANboards=%zu, serial='%s' @ %u baud\n",
                hwCfg_.robotName.c_str(), hwCfg_.canboards.size(),
                hwCfg_.serialType.c_str(), hwCfg_.baudrate);

    if (!detectAndInitPorts(hwCfg_, errOut))
    {
        shutdown();
        return false;
    }

    handshakePorts(externalQuit);
    if (externalQuit && externalQuit->load())
    {
        shutdown();
        return false;
    }

    if (slaveVersion_ < 4.0f)
    {
        funV_ = FUN_V1;
        detectMotorPositions(externalQuit);
    }
    else
    {
        funV_ = FUN_V2;
        detectMotorVersions(externalQuit);
    }

    initialized_.store(true);
    std::printf("[motor_driver] MotorRobot initialized (%zu motors across %zu CAN ports).\n",
                motors_.size(), ports_.size());
    std::fflush(stdout);
    return true;
}

void MotorRobot::sendMotorCommands()
{
    for (MotorHandle* m : motors_)
    {
        if (m->posLimitFlag() != 0 || m->torLimitFlag() != 0)
        {
            setStop();
            return;
        }
    }
    for (auto& ch : ports_)
    {
        std::lock_guard<std::mutex> lk(ch->txMutex);
        if (ch->txMsg.head.s.head == 0xF7)
        {
            ch->sendTxLocked();
        }
    }
}

void MotorRobot::sendGetMotorStateCmd()
{
    const uint8_t broadcast = 0x7F;
    if (funV_ >= FUN_V4)
    {
        for (auto& ch : ports_)
        {
            ch->sendFrame(MODE_MOTOR_STATE2, &broadcast, 1);
        }
    }
    else if (funV_ >= FUN_V2 || hwCfg_.controlType == 0)
    {
        for (auto& ch : ports_)
        {
            ch->sendFrame(MODE_MOTOR_STATE, &broadcast, 1);
        }
    }
    else
    {
        for (MotorHandle* m : motors_)
        {
            m->setVelocity(0.0f);
        }
        sendMotorCommands();
    }
}

void MotorRobot::setStop()
{
    const uint8_t broadcast = 0x7F;
    for (auto& ch : ports_)
    {
        ch->sendFrame(MODE_STOP, &broadcast, 1);
    }
}

bool MotorRobot::hasSerialError() const
{
    for (const auto& ch : ports_)
    {
        if (ch->serialError.load())
        {
            return true;
        }
    }
    return false;
}

int MotorRobot::canPortMotorCount(int idx) const
{
    if (idx < 0 || static_cast<size_t>(idx) >= ports_.size())
    {
        return 0;
    }
    return ports_[static_cast<size_t>(idx)]->motorNum;
}

void MotorRobot::shutdown()
{
    if (shutDown_.exchange(true))
    {
        return;
    }

    if (!ports_.empty())
    {
        // Send MODE_STOP twice while serial ports are still open, then wait briefly to flush TX.
        setStop();
        setStop();
        for (auto& ch : ports_)
        {
            ch->serial.flush();
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));

        // Signal all receive threads to stop cleanly (poll timeout = 20 ms -> exits in <= 25 ms).
        for (auto& ch : ports_)
        {
            ch->running.store(false);
        }
        for (auto& ch : ports_)
        {
            if (ch->recvThread.joinable())
            {
                ch->recvThread.join();
            }
            ch->serial.close();
        }
    }

    motors_.clear();
    ports_.clear();
    initialized_.store(false);
}

} // namespace hightorque_hw
