/**
 * @file hightorque_rl_inference.cpp
 * @brief HighTorque RL Inference Package - Main implementation
 *        高擎机电强化学习推理功能包 - 主实现文件
 *
 * Aligned with Mini_Pi_RL_Baseline (Pai_ppo / Dec22_17-17-55_v1) and
 * hightorque_rl_control_box (Mini Pi 12-DoF, model_type = "pi").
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
 *
 * Note on hardware zero/direction:
 * LowlevelControllerNode (sim2real_master_node with pi_pd_config.yaml) already applies
 * map_index, direction, and urdf_offset [-0.25, 0, 0, 0.65, -0.40, 0, ...] between
 * physical motors and the robot-frame topics (/sim2real_master_node/rbt_state and /pi_all).
 */

#include "hightorque_rl_inference/hightorque_rl_inference.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <atomic>
#include <mutex>
#include <sensor_msgs/Joy.h>
#include <sstream>
#include <yaml-cpp/yaml.h>
#include <ros/package.h>

namespace hightorque_rl_inference
{

    static std::atomic<bool> gJoyReady(false);
    static sensor_msgs::Joy gJoyMsg;

    /**
     * @brief Joystick callback for capturing button inputs
     *        手柄回调函数，用于捕获按钮输入
     */
    static void joyCallback(const sensor_msgs::Joy::ConstPtr& msg)
    {
        gJoyMsg = *msg;
        gJoyReady.store(true);
    }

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

        cmdLinVelScale_ = 2.0;
        cmdAngVelScale_ = 1.0;
        rbtLinPosScale_ = 1.0;
        rbtLinVelScale_ = 0.05;
        rbtAngVelScale_ = 1.0;
        actionScale_ = 0.25;
        standbyActionScale_ = 0.05;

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
        if (cmdJointSize_ < numActions_)
        {
            cmdJointSize_ = numActions_;
        }

        std::vector<int> identityMap(numActions_);
        for (int i = 0; i < numActions_; ++i)
        {
            identityMap[i] = i;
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
        ROS_INFO("  rl_ctrl_freq: %.1f Hz, cycle_time: %.3f s", rlCtrlFreq_, cycleTime_);
        ROS_INFO("  obs_scales: cmd_lin=%.2f, cmd_ang=%.2f, dof_pos=%.2f, dof_vel=%.3f, ang_vel=%.2f",
                 cmdLinVelScale_, cmdAngVelScale_, rbtLinPosScale_, rbtLinVelScale_, rbtAngVelScale_);
        ROS_INFO("  action_scale: %.3f (standby: %.3f)", actionScale_, standbyActionScale_);
        ROS_INFO("  cmd_vel limits: x=[%.2f, %.2f], y=[%.2f, %.2f], yaw=[%.2f, %.2f]",
                 cmdVelXMin_, cmdVelXMax_, cmdVelYMin_, cmdVelYMax_, cmdVelYawMin_, cmdVelYawMax_);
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
        quit_ = true;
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

    bool HighTorqueRLInference::init()
    {
        std::string topicName = "/" + modelType_ + "_all";
        jointCmdPub_ = nh_->advertise<sensor_msgs::JointState>(topicName, 1000);

        std::string presetTopic = "/" + modelType_ + "_preset";
        presetPub_ = nh_->advertise<sensor_msgs::JointState>(presetTopic, 10);

        ROS_INFO("Publishing joint commands to: %s (preset: %s)", topicName.c_str(), presetTopic.c_str());

        robotStateSub_ = nh_->subscribe("/sim2real_master_node/rbt_state", 100, &HighTorqueRLInference::robotStateCallback, this);
        motorStateSub_ = nh_->subscribe("/sim2real_master_node/mtr_state", 100, &HighTorqueRLInference::motorStateCallback, this);
        imuSub_ = nh_->subscribe("/imu/data", 100, &HighTorqueRLInference::imuCallback, this);
        cmdVelSub_ = nh_->subscribe("/cmd_vel", 50, &HighTorqueRLInference::cmdVelCallback, this);

        std::string joy_topic = "/joy";
        nh_->param<std::string>("joy_topic", joy_topic, joy_topic);
        static ros::Subscriber joy_sub = nh_->subscribe(joy_topic, 10, joyCallback);

        ros::Rate rate(100);
        int timeout = 50;
        while (ros::ok() && (!stateReceived_ || !imuReceived_) && timeout > 0)
        {
            ros::spinOnce();
            rate.sleep();
            timeout--;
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
            rawAction_[i] = static_cast<double>(std::clamp(outputData[i], clipActionsLower_[i], clipActionsUpper_[i]));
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

    void HighTorqueRLInference::robotStateCallback(const sensor_msgs::JointState::ConstPtr& msg)
    {
        if (msg->position.size() < static_cast<size_t>(numActions_))
        {
            return;
        }

        std::unique_lock<std::shared_timed_mutex> lk(mutex_);
        for (int i = 0; i < numActions_; ++i)
        {
            robotJointPositions_[i] = msg->position[i];
            if (msg->velocity.size() >= static_cast<size_t>(numActions_))
            {
                robotJointVelocities_[i] = msg->velocity[i];
            }
        }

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
                motorJointPositions_[policyIdx] = msg->position[i] * motorDirection_[i];
                if (msg->velocity.size() >= static_cast<size_t>(numActions_))
                {
                    motorJointVelocities_[policyIdx] = msg->velocity[i] * motorDirection_[i];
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
        if (!imuReceived_)
        {
            imuReceived_ = true;
        }
    }

    void HighTorqueRLInference::cmdVelCallback(const geometry_msgs::Twist::ConstPtr& msg)
    {
        command_[0] = std::clamp(msg->linear.x, cmdVelXMin_, cmdVelXMax_);
        command_[1] = std::clamp(msg->linear.y, cmdVelYMin_, cmdVelYMax_);
        command_[2] = std::clamp(msg->angular.z, cmdVelYawMin_, cmdVelYawMax_);
    }

    void HighTorqueRLInference::run()
    {
        ros::Rate rate(rlCtrlFreq_);
        static ros::Time lastTrigger(0);

        while (ros::ok() && !quit_)
        {
            ros::spinOnce();

            if (gJoyReady.load())
            {
                int axis2 = 2, axis5 = 5, btn_start = 7, btn_lb = 4;
                nh_->param("joy_axis2", axis2, axis2);
                nh_->param("joy_axis5", axis5, axis5);
                nh_->param("joy_button_start", btn_start, btn_start);
                nh_->param("joy_button_lb", btn_lb, btn_lb);

                bool ltPressed = (axis2 >= 0 && axis2 < (int)gJoyMsg.axes.size()) && (std::abs(gJoyMsg.axes[axis2]) > 0.8);
                bool rtPressed = (axis5 >= 0 && axis5 < (int)gJoyMsg.axes.size()) && (std::abs(gJoyMsg.axes[axis5]) > 0.8);
                bool startPressed = (btn_start >= 0 && btn_start < (int)gJoyMsg.buttons.size()) && (gJoyMsg.buttons[btn_start] == 1);
                bool lbPressed = (btn_lb >= 0 && btn_lb < (int)gJoyMsg.buttons.size()) && (gJoyMsg.buttons[btn_lb] == 1);

                bool triggerReset = ltPressed && rtPressed && startPressed;
                bool triggerToggle = ltPressed && rtPressed && lbPressed;

                // LT+RT+START: 从 NOT_READY 进入 RL 模式（STANDBY）
                if (triggerReset && (ros::Time::now() - lastTrigger).toSec() > 1.0)
                {
                    if (currentState_ == NOT_READY)
                    {
                        lastTrigger = ros::Time::now();

                        double reset_duration = 2.0;
                        nh_->param("reset_duration", reset_duration, reset_duration);

                        sensor_msgs::JointState preset;
                        preset.header.frame_id = "zero";
                        preset.header.stamp.fromSec(reset_duration);

                        presetPub_.publish(preset);
                        ros::Duration(reset_duration).sleep();
                        resetHistory();
                        currentState_ = STANDBY;
                        ROS_INFO("State transition: NOT_READY -> STANDBY");
                    }
                }

                if (triggerToggle && (ros::Time::now() - lastTrigger).toSec() > 1.0)
                {
                    if (currentState_ == STANDBY || currentState_ == RUNNING)
                    {
                        lastTrigger = ros::Time::now();

                        if (currentState_ == STANDBY)
                        {
                            step_ = 0.0;
                            currentState_ = RUNNING;
                            ROS_INFO("State transition: STANDBY -> RUNNING");
                        }
                        else if (currentState_ == RUNNING)
                        {
                            currentState_ = STANDBY;
                            ROS_INFO("State transition: RUNNING -> STANDBY");
                        }
                    }
                }
            }

            if (currentState_ == NOT_READY)
            {
                rate.sleep();
                continue;
            }

            updateObservation();
            updateAction();

            sensor_msgs::JointState msg;
            msg.header.stamp = ros::Time(0);
            msg.position.assign(cmdJointSize_, 0.0);

            // RUNNING 使用训练 action_scale (0.25)，STANDBY 使用保守缩放 standbyActionScale_ (0.05)
            double scale = (currentState_ == RUNNING) ? actionScale_ : standbyActionScale_;

            for (int i = 0; i < numActions_; ++i)
            {
                // 二级裁剪：计算目标关节角后施加物理安全限位
                double targetQ = rawAction_[i] * scale + defaultDofPos_[i];
                targetQ = std::clamp(targetQ,
                                     static_cast<double>(clipOutputLower_[i]),
                                     static_cast<double>(clipOutputUpper_[i]));
                int rbtIdx = policyToRbtMap_[i];
                if (rbtIdx >= 0 && rbtIdx < cmdJointSize_)
                {
                    msg.position[rbtIdx] = targetQ * jointDirection_[i];
                }
            }

            jointCmdPub_.publish(msg);
            rate.sleep();
        }
    }

} // namespace hightorque_rl_inference
