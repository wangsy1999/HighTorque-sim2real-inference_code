#ifndef HIGHTORQUE_RL_INFERENCE_HARDWARE_MOTOR_DRIVER_H
#define HIGHTORQUE_RL_INFERENCE_HARDWARE_MOTOR_DRIVER_H

#include "hightorque_rl_inference/hardware/serial_port.h"

#include <atomic>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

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

/**
 * @brief Single HighTorque motor handle mapped into its parent CANPort's TX frame.
 */
class MotorHandle
{
public:
    MotorHandle(int id,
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
                int idMax);

    void setPosVelTqeKpKd(float position, float velocity, float torque, float kp, float kd);
    void setPosVelTqeKpKd2(float position, float velocity, float torque, float kp, float kd);
    void setVelocity(float velocity);

    void onFeedback(uint8_t mode, uint8_t fault, int16_t posRaw, int16_t velRaw, int16_t tqeRaw, double nowSec);
    void onVersion(const CdcRxMotorVersion& v);

    MotorState getState() const;
    CdcRxMotorVersion getVersion() const;

    int id() const { return id_; }
    int canportId() const { return canportId_; }
    int canboardId() const { return canboardId_; }
    const std::string& name() const { return name_; }
    void setType(MotorType t) { type_ = t; }
    MotorType type() const { return type_; }

    int posLimitFlag() const { return posLimitFlag_.load(); }
    int torLimitFlag() const { return torLimitFlag_.load(); }

private:
    int id_{0};
    int num_{0};
    int canportId_{0};
    int canboardId_{0};
    std::string name_;
    MotorType type_{MotorType::Null};
    bool posLimitEnable_{false};
    float posUpper_{0.0f};
    float posLower_{0.0f};
    bool torLimitEnable_{false};
    float torUpper_{0.0f};
    float torLower_{0.0f};
    CdcTrMessage* txMsg_{nullptr};
    std::mutex* txMutex_{nullptr};
    int idMax_{0};

    mutable std::mutex stateMutex_;
    MotorState state_;
    CdcRxMotorVersion version_{};
    std::atomic<int> posLimitFlag_{0};
    std::atomic<int> torLimitFlag_{0};
};

struct MotorYamlConfig
{
    std::string type;
    int id{0};
    std::string name;
    int num{0};
    bool posLimitEnable{false};
    float posUpper{5.0f};
    float posLower{-5.0f};
    bool torLimitEnable{false};
    float torUpper{5.0f};
    float torLower{-3.0f};
};

struct CanPortYamlConfig
{
    int serialId{1};
    std::vector<MotorYamlConfig> motors;
};

struct CanBoardYamlConfig
{
    std::vector<CanPortYamlConfig> ports;
};

struct RobotHardwareConfig
{
    std::string robotName{"mini pai"};
    std::string serialType{"/dev/ttyACM"};
    uint32_t baudrate{4000000};
    int controlType{12};
    std::vector<CanBoardYamlConfig> canboards;

    static bool loadFromYaml(const std::string& path, RobotHardwareConfig& out, std::string* errOut = nullptr);
};

/**
 * @brief Native ROS-free HighTorque robot motor bus driver (replaces livelybot_serial::robot).
 *        Supports clean bounded-time shutdown with zero thread-join deadlocks.
 */
class MotorRobot
{
public:
    MotorRobot() = default;
    ~MotorRobot();

    MotorRobot(const MotorRobot&) = delete;
    MotorRobot& operator=(const MotorRobot&) = delete;

    bool init(const std::string& robotParamYaml,
              std::atomic<bool>* externalQuit = nullptr,
              std::string* errOut = nullptr);
    void shutdown();

    size_t motorCount() const { return motors_.size(); }
    MotorHandle* motor(size_t index) { return motors_[index]; }
    const MotorHandle* motor(size_t index) const { return motors_[index]; }

    void sendMotorCommands();
    void sendGetMotorStateCmd();
    void setStop();

    bool hasSerialError() const;
    int canPortCount() const { return static_cast<int>(ports_.size()); }
    int canPortMotorCount(int idx) const;

private:
    struct PortChannel
    {
        int canboardId{0};
        int canportId{0};
        int motorNum{0};
        int idMax{0};
        SerialPort serial;
        std::atomic<bool> running{false};
        std::atomic<bool> serialError{false};
        std::thread recvThread;

        std::mutex txMutex;
        CdcTrMessage txMsg{};

        std::atomic<float> portVersion{0.0f};
        std::atomic<uint8_t> portFunV{FUN_V1};

        std::vector<std::unique_ptr<MotorHandle>> motors;
        std::map<int, MotorHandle*> motorById;

        bool sendTxLocked();
        bool sendFrame(uint8_t cmd, const uint8_t* payload, uint16_t len);
        void recvLoop();
    };

    static int probeCanBoardPortCount(const std::string& devicePath);
    static double monotonicSeconds();

    bool detectAndInitPorts(const RobotHardwareConfig& cfg, std::string* errOut);
    void handshakePorts(std::atomic<bool>* externalQuit);
    void detectMotorVersions(std::atomic<bool>* externalQuit);
    void detectMotorPositions(std::atomic<bool>* externalQuit);

    RobotHardwareConfig hwCfg_;
    std::vector<std::unique_ptr<PortChannel>> ports_;
    std::vector<MotorHandle*> motors_;
    float slaveVersion_{3.0f};
    FunVersion funV_{FUN_V1};
    std::atomic<bool> initialized_{false};
    std::atomic<bool> shutDown_{false};
};

} // namespace hightorque_hw

#endif // HIGHTORQUE_RL_INFERENCE_HARDWARE_MOTOR_DRIVER_H
