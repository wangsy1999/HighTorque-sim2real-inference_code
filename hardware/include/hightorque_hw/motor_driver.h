// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#ifndef HIGHTORQUE_RL_INFERENCE_HARDWARE_MOTOR_DRIVER_H
#define HIGHTORQUE_RL_INFERENCE_HARDWARE_MOTOR_DRIVER_H

#include "hightorque_hw/motor_protocol.h"
#include "hightorque_hw/serial_port.h"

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
