/**
 * @file hightorque_rl_inference.cpp
 * @brief HighTorque RL Inference Package - Main implementation
 *        高擎机电强化学习推理功能包 - 主实现文件
 *
 * Aligned with Mini_Pi_RL_Baseline (Pai_ppo / Dec22_17-17-55_v1) and
 * hightorque_rl_control_box (Mini Pi 12-DoF, model_type = "pi").
 *
 * Dry-run & joint monitor telemetry architecture inspired by wangsy1999/g1_deploy:
 * - Starts in DRY-RUN mode by default (dry_run: true, output_enabled = false):
 *   actuator command publishers (/<model_type>_all, /<model_type>_preset) are NOT
 *   advertised until explicit handover (keyboard '9', joystick LT+RT+RB, or
 *   ~/control_cmd "enable").
 * - In dry-run, reset preview and RKNN policy inference still run live on measured
 *   robot/IMU states, publishing preview targets exclusively to
 *   /hightorque_rl/monitor/dry_run_target for inspection in the web joint monitor.
 * - Enabling real output clears dry-run state back to NOT_READY and requires a fresh
 *   reset from the measured pose before entering STANDBY/RUNNING.
 *
 * Observation vector (47-dim single frame x 15 frame stack = 705-dim):
 * - [0-1]  : Gait phase [sin(2*pi*phase), cos(2*pi*phase)], cycle_time = 0.6 s
 * - [2-4]  : Scaled velocity commands [vx*2.0, vy*2.0, dyaw*1.0]
 * - [5-16] : Joint positions (q - default_dof_pos) * 1.0 (12 DoF)
 * - [17-28]: Joint velocities dq * 0.05 (12 DoF)
 * - [29-40]: Previous raw actions clipped to [-18, 18] (12 DoF)
 * - [41-43]: Base angular velocity * 1.0 (3-axis)
 * - [44-46]: Projected gravity in body frame: q.conjugate() * [0, 0, -1] (3-axis)
 *
 * Joint order (matches Isaac Gym URDF and pi_pd_config.yaml):
 * [l_hip_pitch, l_hip_roll, l_thigh, l_calf, l_ankle_pitch, l_ankle_roll,
 *  r_hip_pitch, r_hip_roll, r_thigh, r_calf, r_ankle_pitch, r_ankle_roll]
 */

#include "hightorque_rl_inference/hightorque_rl_inference.h"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <mutex>
#include <ros/package.h>
#include <sstream>
#include <yaml-cpp/yaml.h>

namespace hightorque_rl_inference
{

    static unsigned char* loadData(FILE* fp, size_t ofst, size_t sz)
    {
        if (NULL == fp)
        {
            return NULL;
        }

        int ret = fseek(fp, ofst, SEEK_SET);
        if (ret != 0)
        {
            printf("blob seek failure.\n");
            return NULL;
        }

        unsigned char* data = (unsigned char*)malloc(sz);
        if (data == NULL)
        {
            printf("buffer malloc failure.\n");
            return NULL;
        }
        size_t readSize = fread(data, 1, sz, fp);
        if (readSize != sz)
        {
            printf("fread size mismatch: read %zu, expected %zu.\n", readSize, sz);
        }
        return data;
    }

    static unsigned char* readFileData(const char* filename, int* modelSize)
    {
        FILE* fp = fopen(filename, "rb");
        if (NULL == fp)
        {
            printf("Open file %s failed.\n", filename);
            return NULL;
        }

        fseek(fp, 0, SEEK_END);
        int size = ftell(fp);

        unsigned char* data = loadData(fp, 0, size);
        fclose(fp);

        *modelSize = size;
        return data;
    }

    static std::vector<std::string> defaultJointNames(int count)
    {
        static const std::vector<std::string> kMiniPiJoints = {
            "l_hip_pitch", "l_hip_roll", "l_thigh", "l_calf", "l_ankle_pitch", "l_ankle_roll",
            "r_hip_pitch", "r_hip_roll", "r_thigh", "r_calf", "r_ankle_pitch", "r_ankle_roll"
        };
        std::vector<std::string> names;
        names.reserve(static_cast<size_t>(std::max(count, 0)));
        for (int i = 0; i < count; ++i)
        {
            if (i < static_cast<int>(kMiniPiJoints.size()))
            {
                names.push_back(kMiniPiJoints[static_cast<size_t>(i)]);
            }
            else
            {
                names.push_back("joint_" + std::to_string(i));
            }
        }
        return names;
    }

    const char* HighTorqueRLInference::stateToString(State state)
    {
        switch (state)
        {
            case NOT_READY: return "NOT_READY";
            case RESETTING: return "RESETTING";
            case STANDBY:   return "STANDBY";
            case RUNNING:   return "RUNNING";
        }
        return "UNKNOWN";
    }

    double HighTorqueRLInference::smoothstep(double u)
    {
        if (u <= 0.0)
        {
            return 0.0;
        }
        if (u >= 1.0)
        {
            return 1.0;
        }
        return u * u * (3.0 - 2.0 * u);
    }

    HighTorqueRLInference::HighTorqueRLInference(std::shared_ptr<ros::NodeHandle> nh)
        : nh_(nh), quit_(false), stateReceived_(false), imuReceived_(false)
    {
        ROS_INFO("=== Loading configuration from YAML ===");

        // 默认值对齐 Mini_Pi_RL_Baseline (Pai_ppo / Dec22_17-17-55_v1) 与 Mini Pi (12-DoF)
        numActions_ = 12;
        cmdJointSize_ = 12;
        numSingleObs_ = 47;
        frameStack_ = 15;
        rlCtrlFreq_ = 50.0;
        cycleTime_ = 0.6;
        clipObs_ = 18.0;
        resetDuration_ = 3.0;
        startupTimeout_ = 10.0;
        stateTimeout_ = 0.5;
        monitorTopicPrefix_ = "/hightorque_rl/monitor";

        dryRun_ = true;
        allowRealOutput_ = true;
        autoDryRun_ = false;
        enableKeyboard_ = true;

        cmdLinVelScale_ = 2.0;
        cmdAngVelScale_ = 1.0;
        rbtLinPosScale_ = 1.0;
        rbtLinVelScale_ = 0.05;
        rbtAngVelScale_ = 1.0;
        actionScale_ = 0.25;
        standbyActionScale_ = 0.0;

        cmdVelXMin_ = -0.30;
        cmdVelXMax_ = 0.60;
        cmdVelYMin_ = -0.30;
        cmdVelYMax_ = 0.30;
        cmdVelYawMin_ = -1.00;
        cmdVelYawMax_ = 1.00;

        clipActionsLower_.assign(numActions_, -18.0f);
        clipActionsUpper_.assign(numActions_, 18.0f);
        clipOutputLower_ = {-1.00f, -0.45f, -0.65f, -1.30f, -0.75f, -0.40f,
                            -1.00f, -0.45f, -0.65f, -1.30f, -0.75f, -0.40f};
        clipOutputUpper_ = {1.00f, 0.45f, 0.65f, 1.30f, 0.75f, 0.40f,
                            1.00f, 0.45f, 0.65f, 1.30f, 0.75f, 0.40f};

        defaultDofPos_.assign(numActions_, 0.0);
        policyToRbtMap_ = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11};
        jointDirection_.assign(numActions_, 1);

        // 对齐 pi_pd_config.yaml（仅用于 mtr_state 映射及配置参考）
        motorDirection_ = {1, 1, -1, -1, 1, 1, -1, 1, -1, 1, -1, 1};
        actualToPolicyMap_ = {5, 4, 3, 2, 1, 0, 11, 10, 9, 8, 7, 6};
        urdfOffset_ = {-0.25, 0.00, 0.00, 0.65, -0.40, 0.00,
                       -0.25, 0.00, 0.00, 0.65, -0.40, 0.00};

        std::string pkgPath = ros::package::getPath("hightorque_rl_inference");
        std::string configFile = pkgPath + "/config_example.yaml";
        nh_->param<std::string>("config_file", configFile, configFile);

        std::string policyName = "pai_ppo_dec22_v1_10001_rk3588.rknn";
        modelType_ = "pi";

        ROS_INFO("Loading config from: %s", configFile.c_str());

        try
        {
            YAML::Node config = YAML::LoadFile(configFile);

            numActions_ = config["num_actions"].as<int>(numActions_);
            cmdJointSize_ = config["cmd_joint_size"].as<int>(numActions_);
            numSingleObs_ = config["num_single_obs"].as<int>(numSingleObs_);
            frameStack_ = config["frame_stack"].as<int>(frameStack_);
            clipObs_ = config["clip_obs"].as<double>(clipObs_);

            if (config["model_type"])
            {
                modelType_ = config["model_type"].as<std::string>();
            }
            policyName = config["policy_name"].as<std::string>(policyName);

            double dt = config["dt"].as<double>(0.001);
            int decimation = config["decimation"].as<int>(20);
            rlCtrlFreq_ = 1.0 / (dt * decimation);

            if (config["cycle_time"])
            {
                cycleTime_ = config["cycle_time"].as<double>();
            }
            else if (config["frequency"])
            {
                // 兼容 hightorque_rl_control_box/walk/humanoidgym.yaml 的命名习惯（frequency 字段实际为周期秒数）
                cycleTime_ = config["frequency"].as<double>();
            }

            resetDuration_ = config["reset_duration"].as<double>(resetDuration_);
            startupTimeout_ = config["startup_timeout"].as<double>(startupTimeout_);
            stateTimeout_ = config["state_timeout"].as<double>(stateTimeout_);
            dryRun_ = config["dry_run"].as<bool>(dryRun_);
            allowRealOutput_ = config["allow_real_output"].as<bool>(allowRealOutput_);
            autoDryRun_ = config["auto_dry_run"].as<bool>(autoDryRun_);
            enableKeyboard_ = config["enable_keyboard"].as<bool>(enableKeyboard_);
            monitorTopicPrefix_ = config["monitor_topic_prefix"].as<std::string>(monitorTopicPrefix_);

            if (config["joint_names"])
            {
                jointNames_ = config["joint_names"].as<std::vector<std::string>>();
            }

            cmdLinVelScale_ = config["cmd_lin_vel_scale"].as<double>(cmdLinVelScale_);
            cmdAngVelScale_ = config["cmd_ang_vel_scale"].as<double>(cmdAngVelScale_);
            rbtLinPosScale_ = config["rbt_lin_pos_scale"].as<double>(rbtLinPosScale_);
            rbtLinVelScale_ = config["rbt_lin_vel_scale"].as<double>(rbtLinVelScale_);
            rbtAngVelScale_ = config["rbt_ang_vel_scale"].as<double>(rbtAngVelScale_);
            actionScale_ = config["action_scale"].as<double>(actionScale_);
            standbyActionScale_ = config["standby_action_scale"].as<double>(standbyActionScale_);

            cmdVelXMin_ = config["cmd_vel_x_min"].as<double>(cmdVelXMin_);
            cmdVelXMax_ = config["cmd_vel_x_max"].as<double>(cmdVelXMax_);
            cmdVelYMin_ = config["cmd_vel_y_min"].as<double>(cmdVelYMin_);
            cmdVelYMax_ = config["cmd_vel_y_max"].as<double>(cmdVelYMax_);
            cmdVelYawMin_ = config["cmd_vel_yaw_min"].as<double>(cmdVelYawMin_);
            cmdVelYawMax_ = config["cmd_vel_yaw_max"].as<double>(cmdVelYawMax_);

            if (config["clip_actions_lower"] && config["clip_actions_upper"])
            {
                std::vector<double> clipLower = config["clip_actions_lower"].as<std::vector<double>>();
                std::vector<double> clipUpper = config["clip_actions_upper"].as<std::vector<double>>();
                clipActionsLower_.assign(numActions_, -18.0f);
                clipActionsUpper_.assign(numActions_, 18.0f);
                for (int i = 0; i < numActions_ && i < (int)clipLower.size() && i < (int)clipUpper.size(); ++i)
                {
                    clipActionsLower_[i] = static_cast<float>(clipLower[i]);
                    clipActionsUpper_[i] = static_cast<float>(clipUpper[i]);
                }
            }

            if (config["clip_output_lower"] && config["clip_output_upper"])
            {
                std::vector<double> outLower = config["clip_output_lower"].as<std::vector<double>>();
                std::vector<double> outUpper = config["clip_output_upper"].as<std::vector<double>>();
                clipOutputLower_.assign(numActions_, -1.5f);
                clipOutputUpper_.assign(numActions_, 1.5f);
                for (int i = 0; i < numActions_ && i < (int)outLower.size() && i < (int)outUpper.size(); ++i)
                {
                    clipOutputLower_[i] = static_cast<float>(outLower[i]);
                    clipOutputUpper_[i] = static_cast<float>(outUpper[i]);
                }
            }

            if (config["default_dof_pos"])
            {
                defaultDofPos_ = config["default_dof_pos"].as<std::vector<double>>();
            }
            if (config["policy_to_rbt_map"])
            {
                policyToRbtMap_ = config["policy_to_rbt_map"].as<std::vector<int>>();
            }
            if (config["joint_direction"])
            {
                jointDirection_ = config["joint_direction"].as<std::vector<int>>();
            }

            if (config["motor_direction"])
            {
                motorDirection_ = config["motor_direction"].as<std::vector<int>>();
            }
            if (config["urdf_dof_pos_offset"])
            {
                urdfOffset_ = config["urdf_dof_pos_offset"].as<std::vector<double>>();
            }
            if (config["map_index"])
            {
                actualToPolicyMap_ = config["map_index"].as<std::vector<int>>();
            }

            ROS_INFO("YAML config loaded successfully.");
        }
        catch (const YAML::Exception& e)
        {
            ROS_ERROR("YAML parsing error: %s", e.what());
            ROS_ERROR("Using built-in Mini Pi (Pai_ppo Dec22_v1) default parameters.");
        }

        // 允许 launch / ROS 参数服务器显式覆盖（仅在参数存在时覆盖，不再误覆盖 YAML 配置）
        nh_->getParam("model_type", modelType_);
        nh_->getParam("urdf_dof_pos_offset", urdfOffset_);
        nh_->getParam("motor_direction", motorDirection_);
        nh_->getParam("actual_to_policy_map", actualToPolicyMap_);
        nh_->getParam("cycle_time", cycleTime_);
        nh_->getParam("cmd_joint_size", cmdJointSize_);
        nh_->getParam("reset_duration", resetDuration_);
        nh_->getParam("startup_timeout", startupTimeout_);
        nh_->getParam("state_timeout", stateTimeout_);
        nh_->getParam("dry_run", dryRun_);
        nh_->getParam("allow_real_output", allowRealOutput_);
        nh_->getParam("auto_dry_run", autoDryRun_);
        nh_->getParam("enable_keyboard", enableKeyboard_);
        nh_->getParam("monitor_topic_prefix", monitorTopicPrefix_);

        if (!allowRealOutput_)
        {
            dryRun_ = true;
        }
        outputEnabled_ = (!dryRun_) && allowRealOutput_;

        if (policyName.empty() || policyName[0] != '/')
        {
            policyPath_ = pkgPath + "/policy/" + policyName;
        }
        else
        {
            policyPath_ = policyName;
        }

        if (cycleTime_ <= 1e-6)
        {
            ROS_WARN("Invalid cycle_time %.4f, fallback to 0.6 s", cycleTime_);
            cycleTime_ = 0.6;
        }
        if (resetDuration_ <= 1e-3)
        {
            ROS_WARN("Invalid reset_duration %.4f, fallback to 3.0 s", resetDuration_);
            resetDuration_ = 3.0;
        }
        if (startupTimeout_ <= 0.1)
        {
            startupTimeout_ = 10.0;
        }
        if (stateTimeout_ <= 0.05)
        {
            stateTimeout_ = 0.5;
        }
        if (cmdJointSize_ < numActions_)
        {
            cmdJointSize_ = numActions_;
        }

        std::vector<int> identityMap(numActions_);
        for (int i = 0; i < numActions_; ++i)
        {
            identityMap[i] = i;
        }

        if (jointNames_.size() != static_cast<size_t>(numActions_))
        {
            jointNames_ = defaultJointNames(numActions_);
        }
        if (defaultDofPos_.size() != static_cast<size_t>(numActions_))
        {
            defaultDofPos_.assign(numActions_, 0.0);
        }
        if (policyToRbtMap_.size() != static_cast<size_t>(numActions_))
        {
            policyToRbtMap_ = identityMap;
        }
        if (jointDirection_.size() != static_cast<size_t>(numActions_))
        {
            jointDirection_.assign(numActions_, 1);
        }
        if (urdfOffset_.size() != static_cast<size_t>(numActions_))
        {
            urdfOffset_.assign(numActions_, 0.0);
        }
        if (motorDirection_.size() != static_cast<size_t>(numActions_))
        {
            motorDirection_.assign(numActions_, 1);
        }
        if (actualToPolicyMap_.size() != static_cast<size_t>(numActions_))
        {
            actualToPolicyMap_ = identityMap;
        }

        ROS_INFO("Inference configuration summary:");
        ROS_INFO("  model_type: %s (cmd_joint_size: %d)", modelType_.c_str(), cmdJointSize_);
        ROS_INFO("  num_actions: %d", numActions_);
        ROS_INFO("  num_single_obs: %d, frame_stack: %d (total obs: %d)",
                 numSingleObs_, frameStack_, numSingleObs_ * frameStack_);
        ROS_INFO("  rl_ctrl_freq: %.1f Hz, cycle_time: %.3f s, reset_duration: %.2f s",
                 rlCtrlFreq_, cycleTime_, resetDuration_);
        ROS_INFO("  obs_scales: cmd_lin=%.2f, cmd_ang=%.2f, dof_pos=%.2f, dof_vel=%.3f, ang_vel=%.2f",
                 cmdLinVelScale_, cmdAngVelScale_, rbtLinPosScale_, rbtLinVelScale_, rbtAngVelScale_);
        ROS_INFO("  action_scale: %.3f (standby: %.3f)", actionScale_, standbyActionScale_);
        ROS_INFO("  cmd_vel limits: x=[%.2f, %.2f], y=[%.2f, %.2f], yaw=[%.2f, %.2f]",
                 cmdVelXMin_, cmdVelXMax_, cmdVelYMin_, cmdVelYMax_, cmdVelYawMin_, cmdVelYawMax_);
        ROS_INFO("  startup_mode: %s (allow_real_output=%s, auto_dry_run=%s)",
                 outputEnabled_ ? "REAL_OUTPUT" : "DRY_RUN (output OFF)",
                 allowRealOutput_ ? "true" : "false",
                 autoDryRun_ ? "true" : "false");
        ROS_INFO("  monitor_topic_prefix: %s", monitorTopicPrefix_.c_str());
        ROS_INFO("  policy_path: %s", policyPath_.c_str());

        robotJointPositions_ = Eigen::VectorXd::Zero(numActions_);
        robotJointVelocities_ = Eigen::VectorXd::Zero(numActions_);
        motorJointPositions_ = Eigen::VectorXd::Zero(numActions_);
        motorJointVelocities_ = Eigen::VectorXd::Zero(numActions_);
        eulerAngles_ = Eigen::Vector3d::Zero();
        projectedGravity_ = Eigen::Vector3d(0.0, 0.0, -1.0);
        baseAngVel_ = Eigen::Vector3d::Zero();
        command_ = Eigen::Vector3d::Zero();
        rawAction_ = Eigen::VectorXd::Zero(numActions_);

        resetStartPos_.assign(numActions_, 0.0);
        resetTargetPos_.assign(numActions_, 0.0);

        observations_ = Eigen::VectorXd::Zero(numSingleObs_);
        for (int i = 0; i < frameStack_; ++i)
        {
            histObs_.push_back(Eigen::VectorXd::Zero(numSingleObs_));
        }
        obsInput_ = Eigen::MatrixXd::Zero(1, numSingleObs_ * frameStack_);

        quat_ = Eigen::Quaterniond::Identity();
        step_ = 0.0;
    }

    HighTorqueRLInference::~HighTorqueRLInference()
    {
        quit_.store(true);
#ifdef PLATFORM_ARM
        if (rknnInitialized_)
        {
            rknn_destroy(ctx_);
            rknnInitialized_ = false;
        }
#endif
    }

    void HighTorqueRLInference::resetHistory()
    {
        step_ = 0.0;
        rawAction_.setZero();
        observations_.setZero();
        for (auto& frame : histObs_)
        {
            frame.setZero();
        }
        obsInput_.setZero();
    }

    void HighTorqueRLInference::initActuatorPublishers()
    {
        if (actuatorPublishersInitialized_ || !allowRealOutput_)
        {
            return;
        }
        std::string topicName = "/" + modelType_ + "_all";
        std::string presetTopic = "/" + modelType_ + "_preset";
        jointCmdPub_ = nh_->advertise<sensor_msgs::JointState>(topicName, 1000);
        presetPub_ = nh_->advertise<sensor_msgs::JointState>(presetTopic, 10);
        actuatorPublishersInitialized_ = true;
        ROS_INFO("Actuator publishers advertised: %s, %s", topicName.c_str(), presetTopic.c_str());
    }

    void HighTorqueRLInference::shutdownActuatorPublishers()
    {
        if (!actuatorPublishersInitialized_)
        {
            return;
        }
        jointCmdPub_.shutdown();
        presetPub_.shutdown();
        actuatorPublishersInitialized_ = false;
        ROS_INFO("Actuator publishers shut down (dry-run isolation active).");
    }

    void HighTorqueRLInference::publishJointCommand(const sensor_msgs::JointState& msg)
    {
        if (!outputEnabled_ || !allowRealOutput_ || !actuatorPublishersInitialized_)
        {
            return;
        }
        for (double q : msg.position)
        {
            if (!std::isfinite(q))
            {
                ROS_ERROR_THROTTLE(1.0, "Refusing to publish non-finite joint command; disarming real output!");
                disableRealOutput();
                return;
            }
        }
        jointCmdPub_.publish(msg);
    }

    void HighTorqueRLInference::publishPresetCommand(const sensor_msgs::JointState& msg)
    {
        if (!outputEnabled_ || !allowRealOutput_ || !actuatorPublishersInitialized_)
        {
            return;
        }
        presetPub_.publish(msg);
    }

    bool HighTorqueRLInference::init()
    {
        // 只读监控遥测发布器始终启动（不涉及执行器发布）
        monitorPub_.init(*nh_, monitorTopicPrefix_, jointNames_);

        // 仅在显式关闭空跑启动（dry_run=false 且 allow_real_output=true）时才提前广告执行器话题；
        // 默认空跑启动下，不创建任何执行器发布者，直到用户显式接管（键盘 9 / 手柄 LT+RT+RB / control_cmd enable）
        if (outputEnabled_)
        {
            initActuatorPublishers();
        }
        else
        {
            ROS_INFO("DRY-RUN mode active: /%s_all and /%s_preset are NOT advertised.",
                     modelType_.c_str(), modelType_.c_str());
        }

        robotStateSub_ = nh_->subscribe("/sim2real_master_node/rbt_state", 100,
                                        &HighTorqueRLInference::robotStateCallback, this);
        motorStateSub_ = nh_->subscribe("/sim2real_master_node/mtr_state", 100,
                                        &HighTorqueRLInference::motorStateCallback, this);
        imuSub_ = nh_->subscribe("/imu/data", 100, &HighTorqueRLInference::imuCallback, this);
        cmdVelSub_ = nh_->subscribe("/cmd_vel", 50, &HighTorqueRLInference::cmdVelCallback, this);
        controlCmdSub_ = nh_->subscribe("control_cmd", 10, &HighTorqueRLInference::controlCmdCallback, this);

        std::string joyTopic = "/joy";
        nh_->param<std::string>("joy_topic", joyTopic, joyTopic);
        nh_->param("joy_axis2", joyAxisLt_, joyAxisLt_);
        nh_->param("joy_axis5", joyAxisRt_, joyAxisRt_);
        nh_->param("joy_button_start", joyBtnStart_, joyBtnStart_);
        nh_->param("joy_button_lb", joyBtnLb_, joyBtnLb_);
        nh_->param("joy_button_rb", joyBtnRb_, joyBtnRb_);
        nh_->param("joy_button_back", joyBtnBack_, joyBtnBack_);
        joySub_ = nh_->subscribe(joyTopic, 10, &HighTorqueRLInference::joyCallback, this);

        ROS_INFO("Waiting for robot state and IMU data (timeout=%.1f s)...", startupTimeout_);
        ros::Rate rate(100);
        int maxTicks = static_cast<int>(startupTimeout_ * 100.0);
        while (ros::ok() && !quit_.load() && (!stateReceived_ || !imuReceived_) && maxTicks > 0)
        {
            ros::spinOnce();
            rate.sleep();
            maxTicks--;
        }
        if (!stateReceived_ || !imuReceived_)
        {
            ROS_ERROR("Timeout waiting for robot data! stateReceived=%d, imuReceived=%d",
                      stateReceived_ ? 1 : 0, imuReceived_ ? 1 : 0);
            return false;
        }

        if (!loadPolicy())
        {
            ROS_ERROR("Failed to load policy from %s", policyPath_.c_str());
            return false;
        }
        return true;
    }

    bool HighTorqueRLInference::loadPolicy()
    {
#ifdef PLATFORM_ARM
        int modelSize = 0;
        unsigned char* modelData = readFileData(policyPath_.c_str(), &modelSize);
        if (!modelData)
        {
            return false;
        }
        int ret = rknn_init(&ctx_, modelData, modelSize, 0, nullptr);
        free(modelData);
        if (ret < 0)
        {
            ROS_ERROR("rknn_init failed! ret=%d", ret);
            return false;
        }
        rknnInitialized_ = true;

        ret = rknn_query(ctx_, RKNN_QUERY_IN_OUT_NUM, &ioNum_, sizeof(ioNum_));
        if (ret < 0)
        {
            ROS_ERROR("rknn_query RKNN_QUERY_IN_OUT_NUM failed! ret=%d", ret);
            return false;
        }

        if (ioNum_.n_input < 1 || ioNum_.n_output < 1)
        {
            ROS_ERROR("Invalid RKNN io count: n_input=%u, n_output=%u", ioNum_.n_input, ioNum_.n_output);
            return false;
        }

        rknn_tensor_attr inputAttr;
        memset(&inputAttr, 0, sizeof(inputAttr));
        inputAttr.index = 0;
        ret = rknn_query(ctx_, RKNN_QUERY_INPUT_ATTR, &inputAttr, sizeof(inputAttr));
        if (ret == RKNN_SUCC)
        {
            ROS_INFO("RKNN input[0]: name=%s, n_elems=%u, type=%d, fmt=%d",
                     inputAttr.name, inputAttr.n_elems, inputAttr.type, inputAttr.fmt);
            if (static_cast<Eigen::Index>(inputAttr.n_elems) != obsInput_.size())
            {
                ROS_ERROR("RKNN input element count mismatch! model=%u, config=%td (num_single_obs=%d * frame_stack=%d)",
                          inputAttr.n_elems, obsInput_.size(), numSingleObs_, frameStack_);
                return false;
            }
        }

        rknn_tensor_attr outputAttr;
        memset(&outputAttr, 0, sizeof(outputAttr));
        outputAttr.index = 0;
        ret = rknn_query(ctx_, RKNN_QUERY_OUTPUT_ATTR, &outputAttr, sizeof(outputAttr));
        if (ret == RKNN_SUCC)
        {
            ROS_INFO("RKNN output[0]: name=%s, n_elems=%u, type=%d",
                     outputAttr.name, outputAttr.n_elems, outputAttr.type);
            if (static_cast<int>(outputAttr.n_elems) != numActions_)
            {
                ROS_ERROR("RKNN output element count mismatch! model=%u, config num_actions=%d",
                          outputAttr.n_elems, numActions_);
                return false;
            }
        }

        memset(rknnInputs_, 0, sizeof(rknnInputs_));
        rknnInputs_[0].index = 0;
        rknnInputs_[0].size = obsInput_.size() * sizeof(float);
        rknnInputs_[0].pass_through = false;
        rknnInputs_[0].type = RKNN_TENSOR_FLOAT32;
        rknnInputs_[0].fmt = RKNN_TENSOR_NHWC;

        memset(rknnOutputs_, 0, sizeof(rknnOutputs_));
        rknnOutputs_[0].want_float = true;
        return true;
#else
        ROS_ERROR("Non-ARM build does not include RKNN runtime.");
        return false;
#endif
    }

    /**
     * @brief Update 47-dim observation vector for Pai_ppo policy
     *        更新强化学习策略的 47 维单帧观测向量并压入 15 帧历史队列
     *
     * Layout (exact match to PaiFreeEnv.compute_observations & sim2sim.py):
     * - [0-1]  : sin(2*pi*phase), cos(2*pi*phase)
     * - [2-4]  : cmd_x * cmd_lin_vel_scale, cmd_y * cmd_lin_vel_scale, cmd_yaw * cmd_ang_vel_scale
     * - [5-16] : (dof_pos - default_dof_pos) * rbt_lin_pos_scale (12)
     * - [17-28]: dof_vel * rbt_lin_vel_scale (12)
     * - [29-40]: previous raw action clipped to [-18, 18] (12)
     * - [41-43]: base_ang_vel * rbt_ang_vel_scale (3)
     * - [44-46]: projected_gravity = q.conjugate() * [0, 0, -1] (3)
     */
    void HighTorqueRLInference::updateObservation()
    {
        if (observations_.size() != numSingleObs_)
        {
            observations_.resize(numSingleObs_);
        }
        observations_.setZero();

        // 步态相位：STANDBY 保持单位圆零相位 (0, 1)，RUNNING 按控制步长递增
        if (currentState_ == STANDBY)
        {
            observations_[0] = 0.0;
            observations_[1] = 1.0;
        }
        else
        {
            observations_[0] = std::sin(2.0 * M_PI * step_);
            observations_[1] = std::cos(2.0 * M_PI * step_);
            step_ += (1.0 / rlCtrlFreq_) / cycleTime_;
            if (step_ >= 1.0)
            {
                step_ -= std::floor(step_);
            }
        }

        double cmdX = (currentState_ == STANDBY) ? 0.0 : command_[0];
        double cmdY = (currentState_ == STANDBY) ? 0.0 : command_[1];
        double cmdYaw = (currentState_ == STANDBY) ? 0.0 : command_[2];

        observations_[2] = cmdX * cmdLinVelScale_;
        observations_[3] = cmdY * cmdLinVelScale_;
        observations_[4] = cmdYaw * cmdAngVelScale_;

        {
            std::shared_lock<std::shared_timed_mutex> lk(mutex_);
            for (int i = 0; i < numActions_; ++i)
            {
                int rbtIdx = policyToRbtMap_[i];
                double q = robotJointPositions_[rbtIdx] * jointDirection_[i] - defaultDofPos_[i];
                double dq = robotJointVelocities_[rbtIdx] * jointDirection_[i];
                observations_[5 + i] = q * rbtLinPosScale_;
                observations_[5 + numActions_ + i] = dq * rbtLinVelScale_;
            }
            observations_.segment(5 + 2 * numActions_, numActions_) = rawAction_;
            observations_.segment(5 + 3 * numActions_, 3) = baseAngVel_ * rbtAngVelScale_;
            observations_.segment(5 + 3 * numActions_ + 3, 3) = projectedGravity_;
        }

        for (int i = 0; i < numSingleObs_; ++i)
        {
            observations_[i] = std::clamp(observations_[i], -clipObs_, clipObs_);
        }

        histObs_.push_back(observations_);
        histObs_.pop_front();
    }

    void HighTorqueRLInference::updateAction()
    {
#ifdef PLATFORM_ARM
        for (int i = 0; i < frameStack_; ++i)
        {
            obsInput_.block(0, i * numSingleObs_, 1, numSingleObs_) = histObs_[i].transpose();
        }

        std::vector<float> inputData(obsInput_.size());
        for (Eigen::Index i = 0; i < obsInput_.size(); ++i)
        {
            inputData[static_cast<size_t>(i)] = static_cast<float>(obsInput_(i));
        }

        rknnInputs_[0].buf = inputData.data();
        int ret = rknn_inputs_set(ctx_, ioNum_.n_input, rknnInputs_);
        if (ret != RKNN_SUCC)
        {
            ROS_ERROR_THROTTLE(1.0, "rknn_inputs_set failed: ret=%d", ret);
            return;
        }

        ret = rknn_run(ctx_, nullptr);
        if (ret != RKNN_SUCC)
        {
            ROS_ERROR_THROTTLE(1.0, "rknn_run failed: ret=%d", ret);
            return;
        }

        ret = rknn_outputs_get(ctx_, ioNum_.n_output, rknnOutputs_, nullptr);
        if (ret != RKNN_SUCC)
        {
            ROS_ERROR_THROTTLE(1.0, "rknn_outputs_get failed: ret=%d", ret);
            return;
        }

        // 一级裁剪：按训练 clip_actions ([-18, 18]) 裁剪原始策略输出，并保留供下一帧观测使用
        const float* outputData = static_cast<const float*>(rknnOutputs_[0].buf);
        for (int i = 0; i < numActions_; ++i)
        {
            float val = outputData[i];
            if (!std::isfinite(val))
            {
                ROS_ERROR_THROTTLE(1.0, "RKNN output[%d] is non-finite! Holding previous action.", i);
                rknn_outputs_release(ctx_, ioNum_.n_output, rknnOutputs_);
                return;
            }
            rawAction_[i] = static_cast<double>(std::clamp(val, clipActionsLower_[i], clipActionsUpper_[i]));
        }

        rknn_outputs_release(ctx_, ioNum_.n_output, rknnOutputs_);
#endif
    }

    void HighTorqueRLInference::quat2euler()
    {
        double x = quat_.x();
        double y = quat_.y();
        double z = quat_.z();
        double w = quat_.w();

        double t0 = 2.0 * (w * x + y * z);
        double t1 = 1.0 - 2.0 * (x * x + y * y);
        double roll = std::atan2(t0, t1);

        double t2 = std::clamp(2.0 * (w * y - z * x), -1.0, 1.0);
        double pitch = std::asin(t2);

        double t3 = 2.0 * (w * z + x * y);
        double t4 = 1.0 - 2.0 * (y * y + z * z);
        double yaw = std::atan2(t3, t4);

        eulerAngles_ << roll, pitch, yaw;
    }

    void HighTorqueRLInference::computeProjectedGravity()
    {
        Eigen::Quaterniond q = quat_;
        if (q.squaredNorm() > 1e-12)
        {
            q.normalize();
            projectedGravity_ = q.conjugate() * Eigen::Vector3d(0.0, 0.0, -1.0);
        }
        else
        {
            projectedGravity_ = Eigen::Vector3d(0.0, 0.0, -1.0);
        }
    }

    bool HighTorqueRLInference::isSensorDataFresh(std::string& reason)
    {
        std::shared_lock<std::shared_timed_mutex> lk(mutex_);
        if (!stateReceived_ || !imuReceived_ || lastStateTime_.isZero() || lastImuTime_.isZero())
        {
            reason = "waiting for initial rbt_state/imu";
            return false;
        }
        ros::Time now = ros::Time::now();
        double stateAge = (now - lastStateTime_).toSec();
        double imuAge = (now - lastImuTime_).toSec();
        if (stateAge > stateTimeout_)
        {
            std::ostringstream oss;
            oss << "rbt_state stale (" << stateAge << " s > " << stateTimeout_ << " s)";
            reason = oss.str();
            return false;
        }
        if (imuAge > stateTimeout_)
        {
            std::ostringstream oss;
            oss << "imu stale (" << imuAge << " s > " << stateTimeout_ << " s)";
            reason = oss.str();
            return false;
        }
        for (int i = 0; i < numActions_; ++i)
        {
            if (!std::isfinite(robotJointPositions_[i]) || !std::isfinite(robotJointVelocities_[i]))
            {
                reason = "non-finite joint state";
                return false;
            }
        }
        if (!baseAngVel_.allFinite() || !projectedGravity_.allFinite())
        {
            reason = "non-finite IMU state";
            return false;
        }
        return true;
    }

    void HighTorqueRLInference::enableRealOutput()
    {
        if (!allowRealOutput_)
        {
            ROS_WARN("Real output handover rejected: allow_real_output=false (locked in dry-run).");
            return;
        }
        if (outputEnabled_)
        {
            ROS_INFO("Real command output is already ENABLED.");
            return;
        }

        std::string reason;
        if (!isSensorDataFresh(reason))
        {
            ROS_ERROR("Cannot enable real output: %s", reason.c_str());
            return;
        }

        // 与 g1_deploy 一致：接管时绝不沿用空跑目标，清除空跑状态并强制退回 NOT_READY，要求重新复位
        currentState_ = NOT_READY;
        command_.setZero();
        resetHistory();

        initActuatorPublishers();
        outputEnabled_ = true;

        ROS_WARN("Command output ENABLED (REAL). Dry-run preview cleared; state -> NOT_READY. "
                 "Trigger reset (P / LT+RT+START / control_cmd 'reset') from measured pose before STANDBY/RUNNING.");
    }

    void HighTorqueRLInference::disableRealOutput()
    {
        currentState_ = NOT_READY;
        command_.setZero();
        resetHistory();
        outputEnabled_ = false;
        shutdownActuatorPublishers();
        ROS_INFO("Command output DISABLED. Switched to DRY-RUN mode (state -> NOT_READY).");
    }

    void HighTorqueRLInference::beginReset()
    {
        command_.setZero();
        resetHistory();

        {
            std::shared_lock<std::shared_timed_mutex> lk(mutex_);
            for (int i = 0; i < numActions_; ++i)
            {
                resetStartPos_[static_cast<size_t>(i)] = robotJointPositions_[i];
            }
        }

        resetTargetPos_.assign(static_cast<size_t>(numActions_), 0.0);
        for (int i = 0; i < numActions_; ++i)
        {
            int rbtIdx = policyToRbtMap_[i];
            if (rbtIdx >= 0 && rbtIdx < numActions_)
            {
                resetTargetPos_[static_cast<size_t>(rbtIdx)] = defaultDofPos_[i] * jointDirection_[i];
            }
        }

        resetStartTime_ = ros::Time::now();
        currentState_ = RESETTING;

        if (outputEnabled_)
        {
            ROS_INFO("State transition -> RESETTING (REAL OUTPUT, %.2f s smoothstep interpolation on /%s_all).",
                     resetDuration_, modelType_.c_str());
        }
        else
        {
            ROS_INFO("State transition -> RESETTING (DRY RUN preview, %.2f s smoothstep interpolation; no actuator commands published).",
                     resetDuration_);
        }
    }

    void HighTorqueRLInference::toggleRunning()
    {
        if (currentState_ == STANDBY)
        {
            if (outputEnabled_)
            {
                std::string reason;
                if (!isSensorDataFresh(reason))
                {
                    ROS_ERROR("Cannot enter RUNNING: %s", reason.c_str());
                    return;
                }
            }
            resetHistory();
            step_ = 0.0;
            currentState_ = RUNNING;
            ROS_INFO("State transition: STANDBY -> RUNNING (%s).",
                     outputEnabled_ ? "REAL OUTPUT" : "DRY RUN");
        }
        else if (currentState_ == RUNNING)
        {
            currentState_ = STANDBY;
            ROS_INFO("State transition: RUNNING -> STANDBY (%s).",
                     outputEnabled_ ? "REAL OUTPUT" : "DRY RUN");
        }
        else
        {
            ROS_WARN("Policy requires completed reset (STANDBY). Current state: %s. "
                     "Trigger reset first (P / LT+RT+START / control_cmd 'reset').",
                     stateToString(currentState_));
        }
    }

    void HighTorqueRLInference::handleKeyboardInput(char key)
    {
        if (key == 0)
        {
            return;
        }
        if (key == ' ')
        {
            ROS_INFO("Space pressed, stopping inference node...");
            quit_.store(true);
            return;
        }
        if (key == '9')
        {
            enableRealOutput();
            return;
        }
        if (key == '0')
        {
            disableRealOutput();
            return;
        }
        if (key == 'p' || key == 'P')
        {
            beginReset();
            return;
        }
        if (key == 'r' || key == 'R')
        {
            toggleRunning();
            return;
        }

        if (currentState_ == RUNNING)
        {
            bool velChanged = true;
            switch (key)
            {
                case 'w': case 'W': command_[0] += 0.1; break;
                case 's': case 'S': command_[0] -= 0.1; break;
                case 'a': case 'A': command_[1] += 0.1; break;
                case 'd': case 'D': command_[1] -= 0.1; break;
                case 'q': case 'Q': command_[2] += 0.1; break;
                case 'e': case 'E': command_[2] -= 0.1; break;
                case 'x': case 'X': command_.setZero(); break;
                default: velChanged = false; break;
            }
            if (velChanged)
            {
                command_[0] = std::clamp(command_[0], cmdVelXMin_, cmdVelXMax_);
                command_[1] = std::clamp(command_[1], cmdVelYMin_, cmdVelYMax_);
                command_[2] = std::clamp(command_[2], cmdVelYawMin_, cmdVelYawMax_);
                ROS_INFO("Velocity command: vx=%.2f, vy=%.2f, dyaw=%.2f",
                         command_[0], command_[1], command_[2]);
            }
        }
    }

    void HighTorqueRLInference::handleControlCommand(const std::string& rawCmd)
    {
        std::string cmd;
        cmd.reserve(rawCmd.size());
        for (unsigned char c : rawCmd)
        {
            if (!std::isspace(c))
            {
                cmd.push_back(static_cast<char>(std::tolower(c)));
            }
        }
        if (cmd.empty())
        {
            return;
        }

        if (cmd == "enable" || cmd == "handover" || cmd == "real")
        {
            enableRealOutput();
        }
        else if (cmd == "disable" || cmd == "dry_run" || cmd == "dry")
        {
            disableRealOutput();
        }
        else if (cmd == "reset")
        {
            beginReset();
        }
        else if (cmd == "toggle")
        {
            toggleRunning();
        }
        else if (cmd == "run")
        {
            if (currentState_ == STANDBY)
            {
                toggleRunning();
            }
            else if (currentState_ != RUNNING)
            {
                ROS_WARN("control_cmd 'run' ignored in state %s (reset to STANDBY first).",
                         stateToString(currentState_));
            }
        }
        else if (cmd == "standby")
        {
            if (currentState_ == RUNNING)
            {
                toggleRunning();
            }
        }
        else if (cmd == "stop" || cmd == "quit")
        {
            ROS_INFO("Received control_cmd '%s', stopping...", cmd.c_str());
            quit_.store(true);
        }
        else
        {
            ROS_WARN("Unknown control_cmd '%s'. Supported: enable, disable, reset, run, standby, toggle, stop.",
                     cmd.c_str());
        }
    }

    void HighTorqueRLInference::handleJoyInput(ros::Time& lastTrigger)
    {
        if (!joyReady_)
        {
            return;
        }

        bool ltPressed = (joyAxisLt_ >= 0 && joyAxisLt_ < static_cast<int>(joyMsg_.axes.size())) &&
                         (std::abs(joyMsg_.axes[static_cast<size_t>(joyAxisLt_)]) > 0.8);
        bool rtPressed = (joyAxisRt_ >= 0 && joyAxisRt_ < static_cast<int>(joyMsg_.axes.size())) &&
                         (std::abs(joyMsg_.axes[static_cast<size_t>(joyAxisRt_)]) > 0.8);
        bool startPressed = (joyBtnStart_ >= 0 && joyBtnStart_ < static_cast<int>(joyMsg_.buttons.size())) &&
                            (joyMsg_.buttons[static_cast<size_t>(joyBtnStart_)] == 1);
        bool lbPressed = (joyBtnLb_ >= 0 && joyBtnLb_ < static_cast<int>(joyMsg_.buttons.size())) &&
                         (joyMsg_.buttons[static_cast<size_t>(joyBtnLb_)] == 1);
        bool rbPressed = (joyBtnRb_ >= 0 && joyBtnRb_ < static_cast<int>(joyMsg_.buttons.size())) &&
                         (joyMsg_.buttons[static_cast<size_t>(joyBtnRb_)] == 1);
        bool backPressed = (joyBtnBack_ >= 0 && joyBtnBack_ < static_cast<int>(joyMsg_.buttons.size())) &&
                           (joyMsg_.buttons[static_cast<size_t>(joyBtnBack_)] == 1);

        if ((ros::Time::now() - lastTrigger).toSec() <= 1.0)
        {
            return;
        }

        if (ltPressed && rtPressed && backPressed)
        {
            lastTrigger = ros::Time::now();
            disableRealOutput();
            return;
        }
        if (ltPressed && rtPressed && rbPressed)
        {
            lastTrigger = ros::Time::now();
            enableRealOutput();
            return;
        }
        if (ltPressed && rtPressed && startPressed)
        {
            lastTrigger = ros::Time::now();
            beginReset();
            return;
        }
        if (ltPressed && rtPressed && lbPressed)
        {
            lastTrigger = ros::Time::now();
            toggleRunning();
            return;
        }
    }

    void HighTorqueRLInference::robotStateCallback(const sensor_msgs::JointState::ConstPtr& msg)
    {
        if (msg->position.size() < static_cast<size_t>(numActions_))
        {
            return;
        }

        for (int i = 0; i < numActions_; ++i)
        {
            if (!std::isfinite(msg->position[static_cast<size_t>(i)]))
            {
                return;
            }
            if (msg->velocity.size() >= static_cast<size_t>(numActions_) &&
                !std::isfinite(msg->velocity[static_cast<size_t>(i)]))
            {
                return;
            }
        }

        std::unique_lock<std::shared_timed_mutex> lk(mutex_);
        for (int i = 0; i < numActions_; ++i)
        {
            robotJointPositions_[i] = msg->position[static_cast<size_t>(i)];
            if (msg->velocity.size() >= static_cast<size_t>(numActions_))
            {
                robotJointVelocities_[i] = msg->velocity[static_cast<size_t>(i)];
            }
        }
        lastStateTime_ = ros::Time::now();

        if (!stateReceived_)
        {
            stateReceived_ = true;
        }
    }

    void HighTorqueRLInference::motorStateCallback(const sensor_msgs::JointState::ConstPtr& msg)
    {
        if (msg->position.size() < static_cast<size_t>(numActions_))
        {
            return;
        }

        std::unique_lock<std::shared_timed_mutex> lk(mutex_);
        for (int i = 0; i < numActions_; ++i)
        {
            int policyIdx = actualToPolicyMap_[i];
            if (policyIdx >= 0 && policyIdx < numActions_)
            {
                motorJointPositions_[policyIdx] = msg->position[static_cast<size_t>(i)] * motorDirection_[i];
                if (msg->velocity.size() >= static_cast<size_t>(numActions_))
                {
                    motorJointVelocities_[policyIdx] = msg->velocity[static_cast<size_t>(i)] * motorDirection_[i];
                }
            }
        }

        if (!stateReceived_)
        {
            stateReceived_ = true;
        }
    }

    void HighTorqueRLInference::imuCallback(const sensor_msgs::Imu::ConstPtr& msg)
    {
        if (!std::isfinite(msg->orientation.x) || !std::isfinite(msg->orientation.y) ||
            !std::isfinite(msg->orientation.z) || !std::isfinite(msg->orientation.w) ||
            !std::isfinite(msg->angular_velocity.x) || !std::isfinite(msg->angular_velocity.y) ||
            !std::isfinite(msg->angular_velocity.z))
        {
            return;
        }

        std::unique_lock<std::shared_timed_mutex> lk(mutex_);
        quat_.x() = msg->orientation.x;
        quat_.y() = msg->orientation.y;
        quat_.z() = msg->orientation.z;
        quat_.w() = msg->orientation.w;
        quat2euler();
        computeProjectedGravity();
        baseAngVel_[0] = msg->angular_velocity.x;
        baseAngVel_[1] = msg->angular_velocity.y;
        baseAngVel_[2] = msg->angular_velocity.z;
        lastImuTime_ = ros::Time::now();
        if (!imuReceived_)
        {
            imuReceived_ = true;
        }
    }

    void HighTorqueRLInference::cmdVelCallback(const geometry_msgs::Twist::ConstPtr& msg)
    {
        if (!std::isfinite(msg->linear.x) || !std::isfinite(msg->linear.y) || !std::isfinite(msg->angular.z))
        {
            return;
        }
        command_[0] = std::clamp(msg->linear.x, cmdVelXMin_, cmdVelXMax_);
        command_[1] = std::clamp(msg->linear.y, cmdVelYMin_, cmdVelYMax_);
        command_[2] = std::clamp(msg->angular.z, cmdVelYawMin_, cmdVelYawMax_);
    }

    void HighTorqueRLInference::joyCallback(const sensor_msgs::Joy::ConstPtr& msg)
    {
        joyMsg_ = *msg;
        joyReady_ = true;
    }

    void HighTorqueRLInference::controlCmdCallback(const std_msgs::String::ConstPtr& msg)
    {
        pendingControlCmds_.push_back(msg->data);
    }

    void HighTorqueRLInference::run()
    {
        std::unique_ptr<KeyboardInput> keyboard;
        if (enableKeyboard_)
        {
            keyboard = std::make_unique<KeyboardInput>();
        }

        ROS_INFO("Ready. Mode: %s | State: NOT_READY",
                 outputEnabled_ ? "REAL OUTPUT" : "DRY RUN (output OFF)");
        ROS_INFO("  Joystick : LT+RT+RB=enable real output, LT+RT+BACK=disarm to dry-run, "
                 "LT+RT+START=reset->STANDBY, LT+RT+LB=STANDBY<->RUNNING");
        if (keyboard && keyboard->isActive())
        {
            ROS_INFO("  Keyboard : 9=enable real output, 0=disarm to dry-run, P=reset->STANDBY, "
                     "R=STANDBY<->RUNNING, W/S/A/D/Q/E/X=cmd_vel, Space=exit");
            ROS_INFO("  Dry seq  : P -> wait -> R (no 9). Real seq: 9 -> P -> wait -> R.");
        }
        else
        {
            ROS_INFO("  Topic cmd: rostopic pub -1 %s/control_cmd std_msgs/String \"data: 'reset'\" "
                     "(enable|disable|reset|run|standby|toggle|stop)",
                     nh_->getNamespace().c_str());
        }

        if (!outputEnabled_ && autoDryRun_)
        {
            ROS_INFO("auto_dry_run=true: starting automatic dry-run reset preview...");
            beginReset();
        }

        ros::Rate rate(rlCtrlFreq_);
        ros::Time lastTrigger(0);
        std::vector<double> targetPositions(static_cast<size_t>(numActions_), 0.0);

        while (ros::ok() && !quit_.load())
        {
            ros::spinOnce();

            if (keyboard)
            {
                char key = keyboard->readKey();
                if (key != 0)
                {
                    handleKeyboardInput(key);
                }
            }

            while (!pendingControlCmds_.empty())
            {
                std::string cmd = pendingControlCmds_.front();
                pendingControlCmds_.pop_front();
                handleControlCommand(cmd);
            }

            handleJoyInput(lastTrigger);

            if (quit_.load())
            {
                break;
            }

            // 每周期发布控制端使能与状态遥测，供只读关节监控页判断 ON / OFF · 空跑
            monitorPub_.publishEnable(outputEnabled_, stateToString(currentState_), command_);

            if (currentState_ == NOT_READY)
            {
                rate.sleep();
                continue;
            }

            if (currentState_ == RESETTING)
            {
                double elapsed = (ros::Time::now() - resetStartTime_).toSec();
                double u = std::clamp(elapsed / resetDuration_, 0.0, 1.0);
                double blend = smoothstep(u);

                sensor_msgs::JointState msg;
                msg.header.stamp = ros::Time(0);
                msg.position.assign(static_cast<size_t>(cmdJointSize_), 0.0);
                bool allFinite = true;

                for (int i = 0; i < numActions_; ++i)
                {
                    size_t idx = static_cast<size_t>(i);
                    double q = resetStartPos_[idx] + blend * (resetTargetPos_[idx] - resetStartPos_[idx]);
                    if (!std::isfinite(q))
                    {
                        allFinite = false;
                        break;
                    }
                    targetPositions[idx] = q;
                    if (i < cmdJointSize_)
                    {
                        msg.position[idx] = q;
                    }
                }

                if (!allFinite)
                {
                    ROS_ERROR_THROTTLE(1.0, "Reset interpolation produced non-finite value; aborting reset.");
                    if (outputEnabled_)
                    {
                        disableRealOutput();
                    }
                    else
                    {
                        currentState_ = NOT_READY;
                    }
                    rate.sleep();
                    continue;
                }

                if (outputEnabled_)
                {
                    monitorPub_.publishTarget(targetPositions, stateToString(currentState_));
                    publishJointCommand(msg);
                }
                else
                {
                    monitorPub_.publishPreview(targetPositions, stateToString(currentState_));
                }

                if (u >= 1.0)
                {
                    resetHistory();
                    currentState_ = STANDBY;
                    ROS_INFO("Reset interpolation complete (%.2f s). State transition: RESETTING -> STANDBY (%s).",
                             resetDuration_, outputEnabled_ ? "REAL OUTPUT" : "DRY RUN");
                    if (!outputEnabled_ && autoDryRun_)
                    {
                        step_ = 0.0;
                        currentState_ = RUNNING;
                        ROS_INFO("auto_dry_run=true: State transition: STANDBY -> RUNNING (DRY RUN).");
                    }
                }

                rate.sleep();
                continue;
            }

            // STANDBY 且 standbyActionScale_ <= 0 时保持复位目标位姿（与 g1_deploy holding 行为一致，无缝衔接复位终点）
            if (currentState_ == STANDBY && standbyActionScale_ <= 0.0)
            {
                sensor_msgs::JointState msg;
                msg.header.stamp = ros::Time(0);
                msg.position.assign(static_cast<size_t>(cmdJointSize_), 0.0);
                for (int i = 0; i < numActions_; ++i)
                {
                    size_t idx = static_cast<size_t>(i);
                    targetPositions[idx] = resetTargetPos_[idx];
                    if (i < cmdJointSize_)
                    {
                        msg.position[idx] = resetTargetPos_[idx];
                    }
                }

                if (outputEnabled_)
                {
                    monitorPub_.publishTarget(targetPositions, stateToString(currentState_));
                    publishJointCommand(msg);
                }
                else
                {
                    monitorPub_.publishPreview(targetPositions, stateToString(currentState_));
                }

                rate.sleep();
                continue;
            }

            // STANDBY 或 RUNNING：执行观测构建与 RKNN 策略推理
            updateObservation();
            updateAction();

            sensor_msgs::JointState msg;
            msg.header.stamp = ros::Time(0);
            msg.position.assign(static_cast<size_t>(cmdJointSize_), 0.0);
            std::fill(targetPositions.begin(), targetPositions.end(), 0.0);

            // RUNNING 使用训练 action_scale (0.25)，STANDBY 使用保守缩放 standbyActionScale_ (0.05)
            double scale = (currentState_ == RUNNING) ? actionScale_ : standbyActionScale_;
            bool allFinite = true;

            for (int i = 0; i < numActions_; ++i)
            {
                // 二级裁剪：计算目标关节角后施加物理安全限位
                double targetQ = rawAction_[i] * scale + defaultDofPos_[i];
                targetQ = std::clamp(targetQ,
                                     static_cast<double>(clipOutputLower_[i]),
                                     static_cast<double>(clipOutputUpper_[i]));
                int rbtIdx = policyToRbtMap_[i];
                double rbtTarget = targetQ * jointDirection_[i];
                if (!std::isfinite(rbtTarget))
                {
                    allFinite = false;
                    break;
                }
                if (rbtIdx >= 0 && rbtIdx < numActions_)
                {
                    targetPositions[static_cast<size_t>(rbtIdx)] = rbtTarget;
                }
                if (rbtIdx >= 0 && rbtIdx < cmdJointSize_)
                {
                    msg.position[static_cast<size_t>(rbtIdx)] = rbtTarget;
                }
            }

            if (!allFinite)
            {
                ROS_ERROR_THROTTLE(1.0, "Computed target contains non-finite value; skipping cycle.");
                if (outputEnabled_)
                {
                    disableRealOutput();
                }
                rate.sleep();
                continue;
            }

            if (outputEnabled_)
            {
                monitorPub_.publishTarget(targetPositions, stateToString(currentState_));
                publishJointCommand(msg);
            }
            else
            {
                monitorPub_.publishPreview(targetPositions, stateToString(currentState_));
            }

            rate.sleep();
        }

        // 退出前向监控发布关闭状态，并释放真实执行器发布者
        if (ros::ok())
        {
            monitorPub_.publishEnable(false, "STOPPED", Eigen::Vector3d::Zero());
            ros::spinOnce();
        }
        shutdownActuatorPublishers();
    }

} // namespace hightorque_rl_inference
