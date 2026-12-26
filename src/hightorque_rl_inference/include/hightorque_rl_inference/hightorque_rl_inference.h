#ifndef HIGHTORQUE_RL_INFERENCE_H
#define HIGHTORQUE_RL_INFERENCE_H

#include "hightorque_rl_inference/keyboard_input.h"
#include "hightorque_rl_inference/monitor_publisher.h"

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
            enum State
            {
                NOT_READY,
                RESETTING,
                STANDBY,
                RUNNING
            };

            enum DirectMotorMode
            {
                DIRECT_RELAXED = 0, // 仅读取电机状态，不下发力矩（空跑 / NOT_READY）
                DIRECT_ACTIVE = 1,  // 执行位置 PD 控制（RESETTING / STANDBY / RUNNING 且已使能实机输出）
                DIRECT_DAMPING = 2  // 保护阻尼模式（kp=0, kd=protect_kd），用于急停/倾角保护/安全退出
            };

            static const char* stateToString(State state);
            static double smoothstep(double u);

            bool loadPolicy();
            void releasePolicy();
            void updateObservation();
            void updateAction();
            void resetHistory();
            void quat2euler();
            void computeProjectedGravity();

            // 直连 livelybot_serial::robot 的底层电机读写与 500 Hz PD 控制
            bool initDirectSdk();
            void pdControlLoop();
            void sendProtectDamping();
            void publishDirectRobotState();
            void setDirectMotorTarget(const std::vector<double>& rbtTargets);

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

            // 发布机器人实测状态（默认 /hightorque_rl/monitor/state，供只读网页监控订阅）
            ros::Publisher rbtStatePub_;

            // 只读监控遥测发布器（独立话题，永不向执行器发布指令）
            MonitorPublisher monitorPub_;

            ros::Subscriber imuSub_;
            ros::Subscriber cmdVelSub_;
            ros::Subscriber joySub_;
            ros::Subscriber controlCmdSub_;

            std::string policyPath_;
            std::string historyOrder_;
            std::string monitorTopicPrefix_;
            std::string rbtStateTopic_;
            std::vector<std::string> jointNames_;
            int numActions_;
            int numSingleObs_;
            int frameStack_;
            bool useGaitPhase_{true};
            bool historyBackfill_{true};
            bool histInitialized_{false};
            std::vector<int> obsTermDims_;
            double rlCtrlFreq_;
            double pdCtrlFreq_;
            double cycleTime_;
            double clipObs_;
            double resetDuration_;
            double effectiveResetDuration_;
            double maxResetSpeed_;
            double startupTimeout_;
            double stateTimeout_;

            // 空跑与安全接管配置（默认启动即空跑，与 g1_deploy 保持一致）
            bool dryRun_{true};
            bool allowRealOutput_{true};
            bool autoDryRun_{false};
            bool enableKeyboard_{true};
            bool outputEnabled_{false};

            // PD 与安全保护配置
            std::vector<double> kp_;
            std::vector<double> kd_;
            double protectKd_{1.0};
            bool tiltProtectEnable_{true};
            double maxTiltRad_{0.90};
            bool faultProtectEnable_{false};
            bool joyVelEnable_{true};
            bool publishRbtState_{true};

            double cmdLinVelScale_;
            double cmdAngVelScale_;
            double rbtLinPosScale_;
            double rbtLinVelScale_;
            double rbtAngVelScale_;
            double actionScale_;
            double standbyActionScale_;

            double cmdVelXMin_;
            double cmdVelXMax_;
            double cmdVelYMin_;
            double cmdVelYMax_;
            double cmdVelYawMin_;
            double cmdVelYawMax_;

            // 一级裁剪：策略原始输出限幅（对齐训练 normalization.clip_actions）
            std::vector<float> clipActionsLower_;
            std::vector<float> clipActionsUpper_;

            // 二级裁剪：缩放后目标关节角安全限幅（对齐实机 clip_output_lower/upper）
            std::vector<float> clipOutputLower_;
            std::vector<float> clipOutputUpper_;

            // Robot关节数据（机器人坐标系下位置/速度/力矩，顺序为 L_0..5, R_0..5）
            Eigen::VectorXd robotJointPositions_;
            Eigen::VectorXd robotJointVelocities_;
            Eigen::VectorXd robotJointEfforts_;

            // Motor关节数据（电机坐标系下位置/速度）
            Eigen::VectorXd motorJointPositions_;
            Eigen::VectorXd motorJointVelocities_;
            std::shared_timed_mutex mutex_; // 传感器数据互斥锁

            // PD 线程共享目标与保护标志
            Eigen::VectorXd directTargetRbtPos_;
            std::mutex targetMutex_;
            std::atomic<DirectMotorMode> directMotorMode_{DIRECT_RELAXED};
            std::atomic<bool> safetyTripped_{false};
            ros::Time dampingUntil_;
            std::mutex dampingMutex_;

            Eigen::Quaterniond quat_;
            Eigen::Vector3d eulerAngles_;
            Eigen::Vector3d projectedGravity_;
            Eigen::Vector3d baseAngVel_;

            Eigen::Vector3d command_;
            ros::Time lastCmdVelTime_;

            Eigen::VectorXd observations_;
            std::deque<Eigen::VectorXd> histObs_;
            Eigen::MatrixXd obsInput_;

            // rawAction_ 保存未乘 actionScale_ 的策略原始输出（供下一帧 obs[29:41] 使用）
            Eigen::VectorXd rawAction_;

            // 策略默认关节角（训练 init_state.joint_pos，Mini Pi 为全 0）
            std::vector<double> defaultDofPos_;
            // 策略关节序（IsaacLab PhysX BFS 交错序）到机器人关节序（L_0..5, R_0..5）的映射与方向
            std::vector<int> policyToRbtMap_;
            std::vector<int> jointDirection_;

            // 机器人关节序到物理电机空间的映射、方向与 URDF 偏置（对齐 pi_pd_config.yaml）
            // 变换公式（与 libsim2real mtr2rbt_map / rbt2mtr_map 完全一致）：
            //   q_rbt[i]        = q_mtr[map_index[i]] * motor_direction[i] - urdf_offset[i]
            //   dq_rbt[i]       = dq_mtr[map_index[i]] * motor_direction[i]
            //   q_mtr_cmd[mIdx] = (q_rbt_cmd[i] + urdf_offset[i]) * motor_direction[i]
            std::vector<double> urdfOffset_;
            std::vector<int> motorDirection_;
            std::vector<int> actualToPolicyMap_;

            // 复位插值状态（机器人坐标系）
            ros::Time resetStartTime_;
            std::vector<double> resetStartPos_;
            std::vector<double> resetTargetPos_;

            // 传感器新鲜度时间戳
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

            double step_;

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

            State currentState_{NOT_READY};
    };

} // namespace hightorque_rl_inference

#endif
