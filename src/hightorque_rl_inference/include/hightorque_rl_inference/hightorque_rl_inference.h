#ifndef HIGHTORQUE_RL_INFERENCE_H
#define HIGHTORQUE_RL_INFERENCE_H

#include "hightorque_rl_inference/keyboard_input.h"
#include "hightorque_rl_inference/monitor_publisher.h"
#include "hightorque_rl_inference/policy_core.h"

#include <Eigen/Dense>
#include <atomic>
#include <deque>
#include <geometry_msgs/Twist.h>
#include <memory>
#include <mutex>
#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/JointState.h>
#include <sensor_msgs/Joy.h>
#include <shared_mutex>
#include <std_msgs/String.h>
#include <string>
#include <thread>
#include <vector>

#ifdef PLATFORM_ARM
#include "rknn_api.h"
#endif

#if __has_include("hardware/robot.h")
#include "hardware/robot.h"
#elif __has_include("livelybot_serial/hardware/robot.h")
#include "livelybot_serial/hardware/robot.h"
#else
#include "robot.h"
#endif

namespace hightorque_rl_inference
{

    class HighTorqueRLInference
    {
        public:
            explicit HighTorqueRLInference(std::shared_ptr<ros::NodeHandle> nh);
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
                DIRECT_RELAXED = 0, // 仅读取电机状态，不下发力矩（空跑 / NOT_READY）
                DIRECT_ACTIVE = 1,  // 执行位置 PD 控制（RESETTING / STANDBY / RUNNING 且已使能实机输出）
                DIRECT_DAMPING = 2  // 保护阻尼模式（kp=0, kd=protect_kd），用于急停/倾角保护/安全退出
            };

            bool loadPolicy();
            void releasePolicy();
            bool runRknnInference(const float* obs, int obsSize, float* rawActionOut, int actionSize);

            // 直连 livelybot_serial::robot 的底层电机读写与 500 Hz PD 控制
            bool initDirectSdk();
            void pdControlLoop();
            void sendProtectDamping();
            void publishDirectRobotState();
            void setDirectMotorTarget(const std::vector<double>& rbtTargets);

            void syncSensorToCore();
            bool isSensorDataFresh(std::string& reason);
            void enableRealOutput();
            void disableRealOutput();
            void beginReset();
            void toggleRunning();
            void handleKeyboardInput(char key);
            void handleControlCommand(const std::string& cmd);
            void handleJoyInput(ros::Time& lastTrigger);

            void imuCallback(const sensor_msgs::Imu::ConstPtr& msg);
            void cmdVelCallback(const geometry_msgs::Twist::ConstPtr& msg);
            void joyCallback(const sensor_msgs::Joy::ConstPtr& msg);
            void controlCmdCallback(const std_msgs::String::ConstPtr& msg);

            std::shared_ptr<ros::NodeHandle> nh_;

            // 零 ROS 核心策略控制器（与无 ROS Sim2Sim 共用同一份 C++ 实现）
            PolicyCore core_;

            // 发布机器人实测状态（默认 /hightorque_rl/monitor/state，供只读网页监控订阅）
            ros::Publisher rbtStatePub_;

            // 只读监控遥测发布器（独立话题，永不向执行器发布指令）
            MonitorPublisher monitorPub_;

            ros::Subscriber imuSub_;
            ros::Subscriber cmdVelSub_;
            ros::Subscriber joySub_;
            ros::Subscriber controlCmdSub_;

            std::string policyPath_;
            bool outputEnabled_{false};

            // Robot关节数据（机器人坐标系下位置/速度/力矩，顺序为 L_0..5, R_0..5）
            Eigen::VectorXd robotJointPositions_;
            Eigen::VectorXd robotJointVelocities_;
            Eigen::VectorXd robotJointEfforts_;
            Eigen::Quaterniond quat_{Eigen::Quaterniond::Identity()};
            Eigen::Vector3d projectedGravity_{0.0, 0.0, -1.0};
            Eigen::Vector3d baseAngVel_{Eigen::Vector3d::Zero()};
            std::shared_timed_mutex mutex_; // 传感器数据互斥锁

            // PD 线程共享目标与保护标志
            Eigen::VectorXd directTargetRbtPos_;
            std::mutex targetMutex_;
            std::atomic<DirectMotorMode> directMotorMode_{DIRECT_RELAXED};
            std::atomic<bool> safetyTripped_{false};
            ros::Time dampingUntil_;
            std::mutex dampingMutex_;

            ros::Time lastCmdVelTime_;
            ros::Time lastStateTime_;
            ros::Time lastImuTime_;

            // 手柄按键/轴配置（Xbox 360 布局：A=0, X=2, BACK=6, START=7；在 init() 中一次性读取）
            int joyBtnA_{0};
            int joyBtnX_{2};
            int joyBtnBack_{6};
            int joyBtnStart_{7};
            int joyVelXAxis_{1};
            int joyVelYAxis_{0};
            int joyVelYawAxis_{3};

            // 手柄按键上升沿检测状态（防止长按重复触发及启动瞬间误触）
            bool joyPrevInitialized_{false};
            bool prevJoyBtnStart_{false};
            bool prevJoyBtnX_{false};
            bool prevJoyBtnA_{false};

            // 手柄与控制命令缓冲
            bool joyReady_{false};
            sensor_msgs::Joy joyMsg_;
            std::deque<std::string> pendingControlCmds_;

            std::atomic<bool> quit_{false};
            std::atomic<bool> controlStopped_{false};
            std::atomic<bool> motorsStopped_{false};
            bool stateReceived_{false};
            bool imuReceived_{false};

#ifdef PLATFORM_ARM
            bool rknnInitialized_{false};
            rknn_context ctx_{};
            rknn_input_output_num ioNum_{};
            rknn_input rknnInputs_[1]{};
            rknn_output rknnOutputs_[1]{};
#endif

            std::shared_ptr<livelybot_serial::robot> rb_;
            std::thread pdThread_;
    };

} // namespace hightorque_rl_inference

#endif
