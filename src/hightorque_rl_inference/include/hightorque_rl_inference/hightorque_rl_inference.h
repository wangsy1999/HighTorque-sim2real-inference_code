#ifndef HIGHTORQUE_RL_INFERENCE_H
#define HIGHTORQUE_RL_INFERENCE_H

#include <ros/ros.h>
#include <sensor_msgs/JointState.h>
#include <sensor_msgs/Imu.h>
#include <geometry_msgs/Twist.h>
#include <Eigen/Dense>
#include <memory>
#include <deque>
#include <shared_mutex>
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
            HighTorqueRLInference(std::shared_ptr<ros::NodeHandle> nh);
            ~HighTorqueRLInference();

            bool init();
            void run();
            void stop() { quit_ = true; }

        private:
            bool loadPolicy();
            void updateObservation();
            void updateAction();
            void resetHistory();
            void quat2euler();
            void computeProjectedGravity();

            void robotStateCallback(const sensor_msgs::JointState::ConstPtr& msg);
            void motorStateCallback(const sensor_msgs::JointState::ConstPtr& msg);
            void imuCallback(const sensor_msgs::Imu::ConstPtr& msg);
            void cmdVelCallback(const geometry_msgs::Twist::ConstPtr& msg);

            std::shared_ptr<ros::NodeHandle> nh_;

            ros::Publisher jointCmdPub_;
            ros::Publisher presetPub_;
            ros::Subscriber robotStateSub_;
            ros::Subscriber motorStateSub_;
            ros::Subscriber imuSub_;
            ros::Subscriber cmdVelSub_;

            std::string modelType_;
            std::string policyPath_;
            int numActions_;
            int cmdJointSize_;
            int numSingleObs_;
            int frameStack_;
            double rlCtrlFreq_;
            double cycleTime_;
            double clipObs_;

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

            double step_;

            bool quit_;
            bool stateReceived_;
            bool imuReceived_;

#ifdef PLATFORM_ARM
            bool rknnInitialized_{false};
            rknn_context ctx_{};
            rknn_input_output_num ioNum_{};
            rknn_input rknnInputs_[1]{};
            rknn_output rknnOutputs_[1]{};
#endif

            // 状态机（类内成员）
            enum State
            {
                NOT_READY,
                STANDBY,
                RUNNING
            };
            State currentState_ = NOT_READY;
    };

} // namespace hightorque_rl_inference

#endif
