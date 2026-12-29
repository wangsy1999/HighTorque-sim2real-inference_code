#ifndef HIGHTORQUE_RL_INFERENCE_H
#define HIGHTORQUE_RL_INFERENCE_H

#include "hightorque_rl_inference/hardware/joystick_input.h"
#include "hightorque_rl_inference/hardware/motor_driver.h"
#include "hightorque_rl_inference/hardware/yesense_imu.h"
#include "hightorque_rl_inference/keyboard_input.h"
#include "hightorque_rl_inference/policy_core.h"
#include "hightorque_rl_inference/telemetry_udp.h"

#include <Eigen/Dense>
#include <atomic>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <shared_mutex>
#include <string>
#include <thread>
#include <vector>

#ifdef PLATFORM_ARM
#include "rknn_api.h"
#endif

namespace hightorque_rl_inference
{

struct RuntimeOptions
{
    std::string configFile;
    std::string robotParamFile;
    std::string policyDir;
    std::string imuSource{"auto"}; // "auto" (UDP from robot_base, fallback serial), "udp", "serial"
    std::string imuPort{"/dev/ttyS7"};
    uint32_t imuBaudrate{460800};
    std::string joyDevice{"/dev/input/js0"};
    bool enableJoystick{true};
    bool hasDryRunOverride{false};
    bool dryRunOverride{true};
    bool hasAllowRealOverride{false};
    bool allowRealOverride{true};
    bool hasAutoDryRunOverride{false};
    bool autoDryRunOverride{false};
    bool hasKeyboardOverride{false};
    bool keyboardOverride{true};
    double resetDurationOverride{-1.0};
    std::string monitorHost{"127.0.0.1"};
    uint16_t monitorPort{kDefaultMonitorUdpPort};
    uint16_t cmdPort{kDefaultCmdUdpPort};
    uint16_t imuUdpPort{kDefaultImuUdpPort};
    uint16_t busCtrlPort{kDefaultBusCtrlUdpPort};
};

class HighTorqueRLInference
{
public:
    explicit HighTorqueRLInference(const RuntimeOptions& opts);
    ~HighTorqueRLInference();

    bool init();
    void run();
    void stop();
    void stopControlAndDamp();
    void stopMotors();
    void requestStop() { quit_.store(true); }

private:
    enum DirectMotorMode
    {
        DIRECT_RELAXED = 0,
        DIRECT_ACTIVE  = 1,
        DIRECT_DAMPING = 2
    };

    static double monotonicNowSec();

    bool loadPolicy();
    void releasePolicy();
    bool runRknnInference(const float* obs, int obsSize, float* rawActionOut, int actionSize);

    bool initImu();
    void imuUdpLoop();
    void onImuSample(const hightorque_hw::ImuSample& sample, bool relayToMonitor);

    bool initMotorDriver();
    void pdControlLoop();
    void sendProtectDamping();
    void publishDirectRobotState();
    void setDirectMotorTarget(const std::vector<double>& rbtTargets);

    void pollUdpCommands();
    bool isSensorDataFresh(std::string& reason);
    void syncSensorToCore();
    void enableRealOutput();
    void disableRealOutput();
    void beginReset();
    void toggleRunning();
    void handleKeyboardInput(char key);
    void handleControlCommand(const std::string& cmd);
    void handleJoyInput(double& lastTriggerSec);

    RuntimeOptions opts_;
    PolicyCore core_;
    std::string policyPath_;

    MonitorTelemetryUdp monitorPub_;
    UdpReceiver cmdUdp_;
    UdpReceiver imuUdp_;
    std::thread imuUdpThread_;
    std::atomic<bool> imuUdpRunning_{false};
    hightorque_hw::YesenseImuDriver serialImu_;
    bool ownsSerialImu_{false};

    hightorque_hw::JoystickInput joystick_;
    bool outputEnabled_{false};

    // 机器人坐标系实测传感器缓存（由 500 Hz PD 线程与 IMU 回调更新）
    Eigen::VectorXd robotJointPositions_;
    Eigen::VectorXd robotJointVelocities_;
    Eigen::VectorXd robotJointEfforts_;
    std::shared_timed_mutex mutex_;

    // PD 线程共享目标与保护标志
    Eigen::VectorXd directTargetRbtPos_;
    std::mutex targetMutex_;
    std::atomic<DirectMotorMode> directMotorMode_{DIRECT_RELAXED};
    std::atomic<bool> safetyTripped_{false};
    double dampingUntilSec_{0.0};
    std::mutex dampingMutex_;

    Eigen::Quaterniond quat_{Eigen::Quaterniond::Identity()};
    Eigen::Vector3d projectedGravity_{0.0, 0.0, -1.0};
    Eigen::Vector3d baseAngVel_{0.0, 0.0, 0.0};
    double lastCmdVelSec_{0.0};

    // 传感器新鲜度时间戳（monotonic 秒）
    double lastStateSec_{0.0};
    double lastImuSec_{0.0};

    // 手柄按键/轴配置（默认映射适配常见手柄：START=使能, X=复位, A=切换运行, BACK=急停退出）
    int joyBtnA_{0};
    int joyBtnX_{2};
    int joyBtnBack_{6};
    int joyBtnStart_{7};
    int joyVelXAxis_{1};
    int joyVelYAxis_{0};
    int joyVelYawAxis_{3};

    bool prevJoyBtnStart_{false};
    bool prevJoyBtnX_{false};
    bool prevJoyBtnA_{false};
    std::deque<std::string> pendingControlCmds_;

    std::atomic<bool> quit_{false};
    std::atomic<bool> controlStopped_{false};
    std::atomic<bool> motorsStopped_{false};
    bool stateReceived_{false};
    bool imuReceived_{false};
    bool acquiredBusFromBase_{false};

#ifdef PLATFORM_ARM
    bool rknnInitialized_{false};
    rknn_context ctx_{};
    rknn_input_output_num ioNum_{};
    rknn_input rknnInputs_[1]{};
    rknn_output rknnOutputs_[1]{};
#endif

    std::unique_ptr<hightorque_hw::MotorRobot> rb_;
    std::thread pdThread_;
};

} // namespace hightorque_rl_inference

#endif // HIGHTORQUE_RL_INFERENCE_H
