#ifndef HIGHTORQUE_RL_INFERENCE_H
#define HIGHTORQUE_RL_INFERENCE_H

#include "hightorque_rl_inference/keyboard_input.h"
#include "hightorque_rl_inference/monitor_publisher.h"

#include <Eigen/Dense>
#include <atomic>
#include <deque>
#include <geometry_msgs/Twist.h>
#include <memory>
#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/JointState.h>
#include <sensor_msgs/Joy.h>
#include <shared_mutex>
#include <std_msgs/String.h>
#include <string>
#include <vector>

#ifdef PLATFORM_ARM
#include "rknn_api.h"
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
            void stop() { quit_.store(true); }

        private:
            enum State
            {
                NOT_READY,
                RESETTING,
                STANDBY,
                RUNNING
            };

            static const char* stateToString(State state);
            static double smoothstep(double u);

            bool loadPolicy();
            void updateObservation();
            void updateAction();
            void resetHistory();
            void quat2euler();
            void computeProjectedGravity();

            void initActuatorPublishers();
            void shutdownActuatorPublishers();
            void publishJointCommand(const sensor_msgs::JointState& msg);
            void publishPresetCommand(const sensor_msgs::JointState& msg);

            bool isSensorDataFresh(std::string& reason);
            void enableRealOutput();
            void disableRealOutput();
            void beginReset();
            void toggleRunning();
            void handleKeyboardInput(char key);
            void handleControlCommand(const std::string& cmd);
            void handleJoyInput(ros::Time& lastTrigger);

            void robotStateCallback(const sensor_msgs::JointState::ConstPtr& msg);
            void motorStateCallback(const sensor_msgs::JointState::ConstPtr& msg);
            void imuCallback(const sensor_msgs::Imu::ConstPtr& msg);
            void cmdVelCallback(const geometry_msgs::Twist::ConstPtr& msg);
            void joyCallback(const sensor_msgs::Joy::ConstPtr& msg);
            void controlCmdCallback(const std_msgs::String::ConstPtr& msg);

            std::shared_ptr<ros::NodeHandle> nh_;

            // 真实执行器发布者：空跑模式下不创建，显式使能接管后才初始化
            ros::Publisher jointCmdPub_;
            ros::Publisher presetPub_;
            bool actuatorPublishersInitialized_{false};

            // 只读监控遥测发布器（独立话题，永不向执行器发布指令）
            MonitorPublisher monitorPub_;

            ros::Subscriber robotStateSub_;
            ros::Subscriber motorStateSub_;
            ros::Subscriber imuSub_;
            ros::Subscriber cmdVelSub_;
            ros::Subscriber joySub_;
            ros::Subscriber controlCmdSub_;

            std::string modelType_;
            std::string policyPath_;
            std::string monitorTopicPrefix_;
            std::vector<std::string> jointNames_;
            int numActions_;
            int cmdJointSize_;
            int numSingleObs_;
            int frameStack_;
            double rlCtrlFreq_;
            double cycleTime_;
            double clipObs_;
            double resetDuration_;
            double startupTimeout_;
            double stateTimeout_;

            // 空跑与安全接管配置（默认启动即空跑，与 g1_deploy 保持一致）
            bool dryRun_{true};
            bool allowRealOutput_{true};
            bool autoDryRun_{false};
            bool enableKeyboard_{true};
            bool outputEnabled_{false};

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

            // Robot关节数据（机器人坐标系下位置/速度，来自 /sim2real_master_node/rbt_state）
            Eigen::VectorXd robotJointPositions_;
            Eigen::VectorXd robotJointVelocities_;

            // Motor关节数据（电机坐标系下位置/速度，来自 /sim2real_master_node/mtr_state）
            Eigen::VectorXd motorJointPositions_;
            Eigen::VectorXd motorJointVelocities_;
            std::shared_timed_mutex mutex_; // 传感器数据互斥锁

            Eigen::Quaterniond quat_;
            Eigen::Vector3d eulerAngles_;
            Eigen::Vector3d projectedGravity_;
            Eigen::Vector3d baseAngVel_;

            Eigen::Vector3d command_;

            Eigen::VectorXd observations_;
            std::deque<Eigen::VectorXd> histObs_;
            Eigen::MatrixXd obsInput_;

            // rawAction_ 保存未乘 actionScale_ 的策略原始输出（供下一帧 obs[29:41] 使用）
            Eigen::VectorXd rawAction_;

            // 策略默认关节角（训练 default_joint_angles，Mini Pi 为全 0，因底层 pi_pd_config 已含 urdf_offset）
            std::vector<double> defaultDofPos_;
            // 策略顺序到 rbt_state / /pi_all 顺序的映射与方向（Mini Pi 下默认为 0..11 与全 +1）
            std::vector<int> policyToRbtMap_;
            std::vector<int> jointDirection_;

            // 参考底层 pi_pd_config.yaml 的电机空间参数（用于 mtr_state 映射）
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

            // 手柄按键/轴配置（在 init() 中一次性读取，避免控制循环内重复访问参数服务器）
            int joyAxisLt_{2};
            int joyAxisRt_{5};
            int joyBtnStart_{7};
            int joyBtnLb_{4};
            int joyBtnRb_{5};
            int joyBtnBack_{6};

            // 手柄与控制命令缓冲
            bool joyReady_{false};
            sensor_msgs::Joy joyMsg_;
            std::deque<std::string> pendingControlCmds_;

            double step_;

            std::atomic<bool> quit_{false};
            bool stateReceived_{false};
            bool imuReceived_{false};

#ifdef PLATFORM_ARM
            bool rknnInitialized_{false};
            rknn_context ctx_{};
            rknn_input_output_num ioNum_{};
            rknn_input rknnInputs_[1]{};
            rknn_output rknnOutputs_[1]{};
#endif

            State currentState_{NOT_READY};
    };

} // namespace hightorque_rl_inference

#endif
