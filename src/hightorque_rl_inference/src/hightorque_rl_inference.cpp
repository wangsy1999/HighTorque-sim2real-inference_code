/**
 * @file hightorque_rl_inference.cpp
 * @brief HighTorque RL Inference Package - ROS1 hardware node backed by PolicyCore.
 *        高擎机电强化学习推理功能包 - 基于零 ROS 核心库 PolicyCore 的实机 ROS1 节点。
 *
 * Direct SDK standalone architecture (via livelybot_serial::robot, NO hightorque_rl_control_box):
 * - All YAML config loading, observation construction (47x5 term-major), history stacking,
 *   smoothstep reset interpolation, action scaling/clipping, and tilt calculation are
 *   delegated to `PolicyCore`, shared verbatim with the ROS-independent MuJoCo sim2sim.
 * - Real motor output is only energized after explicit handover ('9' / Joy START /
 *   control_cmd "enable") AND a fresh smoothstep reset ('P' / Joy X / "reset").
 * - Disarming, tilt/fault protection, Joy BACK, Space, or SIGINT/SIGTERM immediately applies
 *   damping protection (kp=0, kd=protect_kd) before relaxing/stopping motors.
 */

#include "hightorque_rl_inference/hightorque_rl_inference.h"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstring>
#include <mutex>
#include <ros/package.h>
#include <sstream>
#include <std_srvs/Trigger.h>

namespace hightorque_rl_inference
{

    static unsigned char* loadData(FILE* fp, size_t ofst, size_t sz)
    {
        if (NULL == fp)
        {
            return NULL;
        }
        if (fseek(fp, static_cast<long>(ofst), SEEK_SET) != 0)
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
        int size = static_cast<int>(ftell(fp));
        unsigned char* data = loadData(fp, 0, static_cast<size_t>(size));
        fclose(fp);
        *modelSize = size;
        return data;
    }

    HighTorqueRLInference::HighTorqueRLInference(std::shared_ptr<ros::NodeHandle> nh)
        : nh_(nh), core_(PolicyConfig()), quit_(false), stateReceived_(false), imuReceived_(false)
    {
        ROS_INFO("=== Loading configuration from YAML (via shared PolicyCore) ===");

        std::string pkgPath = ros::package::getPath("hightorque_rl_inference");
        std::string configFile = pkgPath + "/config_example.yaml";
        nh_->param<std::string>("config_file", configFile, configFile);
        ROS_INFO("Loading config from: %s", configFile.c_str());

        std::string yamlErr;
        PolicyConfig cfg = PolicyConfig::loadFromYaml(configFile, &yamlErr);
        if (!yamlErr.empty())
        {
            ROS_ERROR("YAML parsing error: %s", yamlErr.c_str());
            ROS_ERROR("Using built-in Mini Pi (Isaac Lab MiniPi-12dof-Velocity) default parameters.");
        }
        else
        {
            ROS_INFO("YAML config loaded successfully.");
        }

        // 允许 launch / ROS 参数服务器显式覆盖
        nh_->getParam("urdf_dof_pos_offset", cfg.urdfOffset);
        nh_->getParam("motor_direction", cfg.motorDirection);
        nh_->getParam("actual_to_policy_map", cfg.mapIndex);
        nh_->getParam("cycle_time", cfg.cycleTime);
        nh_->getParam("reset_duration", cfg.resetDuration);
        nh_->getParam("startup_timeout", cfg.startupTimeout);
        nh_->getParam("state_timeout", cfg.stateTimeout);
        nh_->getParam("dry_run", cfg.dryRun);
        nh_->getParam("allow_real_output", cfg.allowRealOutput);
        nh_->getParam("auto_dry_run", cfg.autoDryRun);
        nh_->getParam("enable_keyboard", cfg.enableKeyboard);
        nh_->getParam("monitor_topic_prefix", cfg.monitorTopicPrefix);
        nh_->getParam("rbt_state_topic", cfg.rbtStateTopic);

        if (!cfg.allowRealOutput)
        {
            cfg.dryRun = true;
        }
        cfg.normalize();
        core_.reconfigure(cfg);

        outputEnabled_ = (!cfg.dryRun) && cfg.allowRealOutput;

        if (cfg.policyName.empty() || cfg.policyName[0] != '/')
        {
            policyPath_ = pkgPath + "/policy/" + cfg.policyName;
        }
        else
        {
            policyPath_ = cfg.policyName;
        }

        const auto& c = core_.config();
        ROS_INFO("Inference configuration summary:");
        ROS_INFO("  backend: direct_sdk (livelybot_serial) + shared PolicyCore");
        ROS_INFO("  num_actions: %d, num_single_obs: %d, frame_stack: %d (total obs: %d, history_order=%s, backfill=%s, gait_phase=%s)",
                 c.numActions, c.numSingleObs, c.frameStack, c.totalObsDim(),
                 c.historyOrder.c_str(), c.historyBackfill ? "true" : "false", c.useGaitPhase ? "true" : "false");
        ROS_INFO("  rl_ctrl_freq: %.1f Hz, pd_ctrl_freq: %.1f Hz, cycle_time: %.3f s, reset_duration: %.2f s",
                 c.rlCtrlFreq, c.pdCtrlFreq, c.cycleTime, c.resetDuration);
        ROS_INFO("  obs_scales: cmd_lin=%.2f, cmd_ang=%.2f, dof_pos=%.2f, dof_vel=%.3f, ang_vel=%.2f",
                 c.cmdLinVelScale, c.cmdAngVelScale, c.rbtLinPosScale, c.rbtLinVelScale, c.rbtAngVelScale);
        ROS_INFO("  action_scale: %.3f (standby: %.3f)", c.actionScale, c.standbyActionScale);
        ROS_INFO("  cmd_vel limits: x=[%.2f, %.2f], y=[%.2f, %.2f], yaw=[%.2f, %.2f]",
                 c.cmdVelXMin, c.cmdVelXMax, c.cmdVelYMin, c.cmdVelYMax, c.cmdVelYawMin, c.cmdVelYawMax);
        ROS_INFO("  startup_mode: %s (allow_real_output=%s, auto_dry_run=%s)",
                 outputEnabled_ ? "REAL_OUTPUT" : "DRY_RUN (output OFF)",
                 c.allowRealOutput ? "true" : "false",
                 c.autoDryRun ? "true" : "false");
        ROS_INFO("  safety: max_reset_speed=%.2f rad/s, tilt_protect=%s(%.2f rad), protect_kd=%.2f",
                 c.maxResetSpeed, c.tiltProtectEnable ? "ON" : "OFF", c.maxTiltRad, c.protectKd);
        ROS_INFO("  monitor_topic_prefix: %s", c.monitorTopicPrefix.c_str());
        ROS_INFO("  policy_path: %s", policyPath_.c_str());

        robotJointPositions_ = Eigen::VectorXd::Zero(c.numActions);
        robotJointVelocities_ = Eigen::VectorXd::Zero(c.numActions);
        robotJointEfforts_ = Eigen::VectorXd::Zero(c.numActions);
        directTargetRbtPos_ = Eigen::VectorXd::Map(c.defaultDofPos.data(), c.numActions);
        lastCmdVelTime_ = ros::Time(0);
        dampingUntil_ = ros::Time(0);
    }

    HighTorqueRLInference::~HighTorqueRLInference()
    {
        stop();
        releasePolicy();
    }

    void HighTorqueRLInference::releasePolicy()
    {
#ifdef PLATFORM_ARM
        if (rknnInitialized_)
        {
            rknn_destroy(ctx_);
            rknnInitialized_ = false;
        }
#endif
    }

    void HighTorqueRLInference::stopControlAndDamp()
    {
        if (controlStopped_.exchange(true))
        {
            return;
        }
        const DirectMotorMode prevMode = directMotorMode_.load();
        const bool wasEnergized = (prevMode == DIRECT_ACTIVE || prevMode == DIRECT_DAMPING);

        // 先通知 PD 线程停止并等待退出，避免多线程并发写串口
        quit_.store(true);
        if (pdThread_.joinable())
        {
            pdThread_.join();
        }

        // 若退出前电机处于使能或阻尼态，在主线程确定性执行 200 ms 阻尼缓冲（kp=0, kd=protect_kd）
        if (rb_ && wasEnergized)
        {
            ROS_INFO("[shutdown] Applying 200 ms protective damping (kp=0, kd=%.2f)...",
                     core_.config().protectKd);
            for (int i = 0; i < 40; ++i)
            {
                sendProtectDamping();
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
        }

        // 零力矩预卸力（kp=0, kd=0, tqe=0），保证即便后续 SDK set_stop / ~robot 异常也不残留力矩
        if (rb_)
        {
            for (size_t i = 0; i < rb_->Motors.size(); ++i)
            {
                rb_->Motors[i]->pos_vel_tqe_kp_kd(0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
            }
            rb_->motor_send_2();
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }

        directMotorMode_.store(DIRECT_RELAXED);
        outputEnabled_ = false;
        core_.resetToNotReady();
        releasePolicy();
    }

    void HighTorqueRLInference::stopMotors()
    {
        if (motorsStopped_.exchange(true))
        {
            return;
        }
        if (rb_)
        {
            rb_->set_stop();
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
    }

    void HighTorqueRLInference::stop()
    {
        stopControlAndDamp();
        stopMotors();
    }

    void HighTorqueRLInference::sendProtectDamping()
    {
        if (!rb_)
        {
            return;
        }
        const float kd = static_cast<float>(core_.config().protectKd);
        for (size_t i = 0; i < rb_->Motors.size(); ++i)
        {
            rb_->Motors[i]->pos_vel_tqe_kp_kd(0.0f, 0.0f, 0.0f, 0.0f, kd);
        }
        rb_->motor_send_2();
    }

    void HighTorqueRLInference::setDirectMotorTarget(const std::vector<double>& rbtTargets)
    {
        const auto& cfg = core_.config();
        if (!outputEnabled_ || !cfg.allowRealOutput)
        {
            return;
        }
        for (double q : rbtTargets)
        {
            if (!std::isfinite(q))
            {
                ROS_ERROR_THROTTLE(1.0, "Refusing non-finite direct motor target; disarming real output!");
                disableRealOutput();
                return;
            }
        }
        {
            std::lock_guard<std::mutex> tlk(targetMutex_);
            for (int i = 0; i < cfg.numActions && i < static_cast<int>(rbtTargets.size()); ++i)
            {
                directTargetRbtPos_[i] = rbtTargets[static_cast<size_t>(i)];
            }
        }
        directMotorMode_.store(DIRECT_ACTIVE);
    }

    void HighTorqueRLInference::publishDirectRobotState()
    {
        const auto& cfg = core_.config();
        if (!cfg.publishRbtState)
        {
            return;
        }
        sensor_msgs::JointState msg;
        msg.header.stamp = ros::Time::now();
        msg.name = cfg.jointNames;
        msg.position.resize(static_cast<size_t>(cfg.numActions));
        msg.velocity.resize(static_cast<size_t>(cfg.numActions));
        msg.effort.resize(static_cast<size_t>(cfg.numActions));
        {
            std::shared_lock<std::shared_timed_mutex> lk(mutex_);
            for (int i = 0; i < cfg.numActions; ++i)
            {
                const size_t idx = static_cast<size_t>(i);
                msg.position[idx] = robotJointPositions_[i];
                msg.velocity[idx] = robotJointVelocities_[i];
                msg.effort[idx] = robotJointEfforts_[i];
            }
        }
        rbtStatePub_.publish(msg);
    }

    void HighTorqueRLInference::syncSensorToCore()
    {
        const int n = core_.config().numActions;
        std::vector<double> q(static_cast<size_t>(n));
        std::vector<double> dq(static_cast<size_t>(n));
        Eigen::Quaterniond qImu;
        Eigen::Vector3d wImu;
        {
            std::shared_lock<std::shared_timed_mutex> lk(mutex_);
            for (int i = 0; i < n; ++i)
            {
                q[static_cast<size_t>(i)] = robotJointPositions_[i];
                dq[static_cast<size_t>(i)] = robotJointVelocities_[i];
            }
            qImu = quat_;
            wImu = baseAngVel_;
        }
        core_.updateJointState(q, dq);
        core_.updateImu(qImu.w(), qImu.x(), qImu.y(), qImu.z(), wImu[0], wImu[1], wImu[2]);
    }

    bool HighTorqueRLInference::initDirectSdk()
    {
        const auto& cfg = core_.config();
        ROS_INFO("=== Initializing Direct SDK (livelybot_serial::robot) ===");
        rb_ = std::make_shared<livelybot_serial::robot>();
        if (rb_->Motors.size() < static_cast<size_t>(cfg.numActions))
        {
            ROS_ERROR("livelybot_serial detected %zu motors, expected at least %d!",
                      rb_->Motors.size(), cfg.numActions);
            return false;
        }

        for (int i = 0; i < cfg.numActions; ++i)
        {
            int mIdx = cfg.mapIndex[static_cast<size_t>(i)];
            if (mIdx < 0 || mIdx >= static_cast<int>(rb_->Motors.size()))
            {
                ROS_ERROR("Invalid map_index[%d]=%d (total motors=%zu)", i, mIdx, rb_->Motors.size());
                return false;
            }
        }

        ROS_INFO("Waiting for valid initial motor feedback from %d motors (timeout=%.1f s)...",
                 cfg.numActions, cfg.startupTimeout);
        ros::Rate waitRate(100);
        int maxAttempts = static_cast<int>(cfg.startupTimeout * 100.0);
        bool allValid = false;
        for (int attempt = 0; attempt < maxAttempts && ros::ok() && !quit_.load(); ++attempt)
        {
            rb_->send_get_motor_state_cmd();
            allValid = true;
            for (int i = 0; i < cfg.numActions; ++i)
            {
                int mIdx = cfg.mapIndex[static_cast<size_t>(i)];
                auto* ms = rb_->Motors[static_cast<size_t>(mIdx)]->get_current_motor_state();
                if (!std::isfinite(ms->position) || std::abs(ms->position) > 900.0f)
                {
                    allValid = false;
                    break;
                }
            }
            if (allValid)
            {
                break;
            }
            ros::spinOnce();
            waitRate.sleep();
        }

        if (!allValid)
        {
            ROS_ERROR("Timeout waiting for valid motor feedback from livelybot_serial!");
            return false;
        }

        {
            std::unique_lock<std::shared_timed_mutex> lk(mutex_);
            for (int i = 0; i < cfg.numActions; ++i)
            {
                int mIdx = cfg.mapIndex[static_cast<size_t>(i)];
                auto* ms = rb_->Motors[static_cast<size_t>(mIdx)]->get_current_motor_state();
                robotJointPositions_[i] = core_.motorToRobotPos(i, static_cast<double>(ms->position));
                robotJointVelocities_[i] = core_.motorToRobotVel(i, static_cast<double>(ms->velocity));
                robotJointEfforts_[i] = static_cast<double>(ms->torque) * cfg.motorDirection[static_cast<size_t>(i)];
            }
            lastStateTime_ = ros::Time::now();
            stateReceived_ = true;
        }

        if (cfg.publishRbtState)
        {
            rbtStatePub_ = nh_->advertise<sensor_msgs::JointState>(cfg.rbtStateTopic, 20);
            ROS_INFO("Publishing measured robot states to: %s", cfg.rbtStateTopic.c_str());
        }

        directMotorMode_.store(DIRECT_RELAXED);
        pdThread_ = std::thread(&HighTorqueRLInference::pdControlLoop, this);
        ROS_INFO("Direct SDK ready (%zu motors, PD loop @ %.1f Hz, initial motor mode = RELAXED).",
                 rb_->Motors.size(), cfg.pdCtrlFreq);
        return true;
    }

    void HighTorqueRLInference::pdControlLoop()
    {
        const auto& cfg = core_.config();
        ros::Rate pdRate(cfg.pdCtrlFreq);
        DirectMotorMode prevMode = DIRECT_RELAXED;
        ros::Time activeRampStart(0);
        constexpr double kKpRampDurationSec = 0.35;
        constexpr double kHardwarePosLimitRad = 3.14;

        while (ros::ok() && !quit_.load())
        {
            bool motorFault = false;
            {
                std::unique_lock<std::shared_timed_mutex> lk(mutex_);
                for (int i = 0; i < cfg.numActions; ++i)
                {
                    int mIdx = cfg.mapIndex[static_cast<size_t>(i)];
                    auto* ms = rb_->Motors[static_cast<size_t>(mIdx)]->get_current_motor_state();
                    if (ms->fault != 0)
                    {
                        motorFault = true;
                        ROS_ERROR_THROTTLE(1.0, "Motor fault on joint[%d] (motor_idx=%d, id=%d): fault=0x%02X",
                                           i, mIdx, ms->ID, ms->fault);
                    }
                    robotJointPositions_[i] = core_.motorToRobotPos(i, static_cast<double>(ms->position));
                    robotJointVelocities_[i] = core_.motorToRobotVel(i, static_cast<double>(ms->velocity));
                    robotJointEfforts_[i] = static_cast<double>(ms->torque) * cfg.motorDirection[static_cast<size_t>(i)];
                }
                lastStateTime_ = ros::Time::now();
                stateReceived_ = true;
            }

            DirectMotorMode mode = directMotorMode_.load();

            if (mode == DIRECT_ACTIVE)
            {
                bool trip = false;
                if (cfg.faultProtectEnable && motorFault)
                {
                    ROS_ERROR("Motor fault protection triggered! Switching to damping protection.");
                    trip = true;
                }
                if (!trip && cfg.tiltProtectEnable)
                {
                    double gz = -1.0;
                    {
                        std::shared_lock<std::shared_timed_mutex> lk(mutex_);
                        gz = projectedGravity_.z();
                    }
                    double tiltRad = std::acos(std::clamp(-gz, -1.0, 1.0));
                    if (tiltRad > cfg.maxTiltRad)
                    {
                        ROS_ERROR("Tilt protection triggered (tilt=%.2f rad > %.2f rad)! Switching to damping.",
                                  tiltRad, cfg.maxTiltRad);
                        trip = true;
                    }
                }
                if (trip)
                {
                    {
                        std::lock_guard<std::mutex> dlk(dampingMutex_);
                        dampingUntil_ = ros::Time::now() + ros::Duration(0.3);
                    }
                    directMotorMode_.store(DIRECT_DAMPING);
                    safetyTripped_.store(true);
                    mode = DIRECT_DAMPING;
                }
            }

            if (mode == DIRECT_ACTIVE)
            {
                if (prevMode != DIRECT_ACTIVE)
                {
                    activeRampStart = ros::Time::now();
                }
                double kpScale = std::clamp(
                    (ros::Time::now() - activeRampStart).toSec() / kKpRampDurationSec,
                    0.0, 1.0);

                Eigen::VectorXd rbtTarget(cfg.numActions);
                {
                    std::lock_guard<std::mutex> tlk(targetMutex_);
                    rbtTarget = directTargetRbtPos_;
                }

                for (int i = 0; i < cfg.numActions; ++i)
                {
                    const size_t idx = static_cast<size_t>(i);
                    int mIdx = cfg.mapIndex[idx];
                    double clampedRbt = std::clamp(rbtTarget[i], -kHardwarePosLimitRad, kHardwarePosLimitRad);
                    float mtrPos = static_cast<float>(core_.robotToMotorPos(i, clampedRbt));
                    rb_->Motors[static_cast<size_t>(mIdx)]->pos_vel_tqe_kp_kd(
                        mtrPos, 0.0f, 0.0f,
                        static_cast<float>(cfg.kp[idx] * kpScale),
                        static_cast<float>(cfg.kd[idx]));
                }
                rb_->motor_send_2();
            }
            else if (mode == DIRECT_DAMPING)
            {
                sendProtectDamping();
                ros::Time until;
                {
                    std::lock_guard<std::mutex> dlk(dampingMutex_);
                    until = dampingUntil_;
                }
                if (!until.isZero() && ros::Time::now() >= until)
                {
                    directMotorMode_.store(DIRECT_RELAXED);
                }
            }
            else
            {
                rb_->send_get_motor_state_cmd();
            }

            prevMode = mode;
            pdRate.sleep();
        }
    }

    bool HighTorqueRLInference::init()
    {
        const auto& cfg = core_.config();
        monitorPub_.init(*nh_, cfg.monitorTopicPrefix, cfg.jointNames);

        imuSub_ = nh_->subscribe("/imu/data", 100, &HighTorqueRLInference::imuCallback, this);
        cmdVelSub_ = nh_->subscribe("/cmd_vel", 50, &HighTorqueRLInference::cmdVelCallback, this);
        controlCmdSub_ = nh_->subscribe("control_cmd", 10, &HighTorqueRLInference::controlCmdCallback, this);

        std::string joyTopic = "/joy";
        nh_->param<std::string>("joy_topic", joyTopic, joyTopic);
        nh_->param("joy_button_a", joyBtnA_, joyBtnA_);
        nh_->param("joy_button_x", joyBtnX_, joyBtnX_);
        nh_->param("joy_button_back", joyBtnBack_, joyBtnBack_);
        nh_->param("joy_button_start", joyBtnStart_, joyBtnStart_);
        nh_->param("joy_vel_x_axis", joyVelXAxis_, joyVelXAxis_);
        nh_->param("joy_vel_y_axis", joyVelYAxis_, joyVelYAxis_);
        nh_->param("joy_vel_yaw_axis", joyVelYawAxis_, joyVelYawAxis_);
        joySub_ = nh_->subscribe(joyTopic, 10, &HighTorqueRLInference::joyCallback, this);

        // 若常驻只读状态读取守护进程正在运行，先请其释放电机串口 (/dev/ttyACM*)
        if (ros::service::exists("/hightorque_rl/state_reader/acquire", false))
        {
            ROS_INFO("Requesting state_reader_supervisor to release motor serial bus...");
            std_srvs::Trigger srv;
            if (ros::service::call("/hightorque_rl/state_reader/acquire", srv) && srv.response.success)
            {
                ROS_INFO("Motor serial bus released by state_reader_supervisor (%s).",
                         srv.response.message.c_str());
                std::this_thread::sleep_for(std::chrono::milliseconds(150));
            }
            else
            {
                ROS_WARN("Failed to acquire motor bus from state_reader_supervisor: %s",
                         srv.response.message.c_str());
            }
        }

        if (!initDirectSdk())
        {
            return false;
        }
        if (!outputEnabled_)
        {
            ROS_INFO("DRY-RUN mode active: motors stay RELAXED (feedback only).");
        }

        ROS_INFO("Waiting for robot state and IMU data (timeout=%.1f s)...", cfg.startupTimeout);
        ros::Rate rate(100);
        int maxTicks = static_cast<int>(cfg.startupTimeout * 100.0);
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
        const auto& cfg = core_.config();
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
            if (static_cast<int>(inputAttr.n_elems) != cfg.totalObsDim())
            {
                ROS_ERROR("RKNN input element count mismatch! model=%u, config=%d (num_single_obs=%d * frame_stack=%d)",
                          inputAttr.n_elems, cfg.totalObsDim(), cfg.numSingleObs, cfg.frameStack);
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
            if (static_cast<int>(outputAttr.n_elems) != cfg.numActions)
            {
                ROS_ERROR("RKNN output element count mismatch! model=%u, config num_actions=%d",
                          outputAttr.n_elems, cfg.numActions);
                return false;
            }
        }

        memset(rknnInputs_, 0, sizeof(rknnInputs_));
        rknnInputs_[0].index = 0;
        rknnInputs_[0].size = static_cast<uint32_t>(cfg.totalObsDim() * sizeof(float));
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

    bool HighTorqueRLInference::runRknnInference(const float* obs, int obsSize, float* rawActionOut, int actionSize)
    {
#ifdef PLATFORM_ARM
        rknnInputs_[0].buf = const_cast<float*>(obs);
        rknnInputs_[0].size = static_cast<uint32_t>(obsSize * sizeof(float));

        int ret = rknn_inputs_set(ctx_, ioNum_.n_input, rknnInputs_);
        if (ret != RKNN_SUCC)
        {
            ROS_ERROR_THROTTLE(1.0, "rknn_inputs_set failed: ret=%d", ret);
            return false;
        }
        ret = rknn_run(ctx_, nullptr);
        if (ret != RKNN_SUCC)
        {
            ROS_ERROR_THROTTLE(1.0, "rknn_run failed: ret=%d", ret);
            return false;
        }
        ret = rknn_outputs_get(ctx_, ioNum_.n_output, rknnOutputs_, nullptr);
        if (ret != RKNN_SUCC)
        {
            ROS_ERROR_THROTTLE(1.0, "rknn_outputs_get failed: ret=%d", ret);
            return false;
        }

        const float* outputData = static_cast<const float*>(rknnOutputs_[0].buf);
        for (int i = 0; i < actionSize; ++i)
        {
            if (!std::isfinite(outputData[i]))
            {
                ROS_ERROR_THROTTLE(1.0, "RKNN output[%d] is non-finite! Holding previous action.", i);
                rknn_outputs_release(ctx_, ioNum_.n_output, rknnOutputs_);
                return false;
            }
            rawActionOut[i] = outputData[i];
        }
        rknn_outputs_release(ctx_, ioNum_.n_output, rknnOutputs_);
        return true;
#else
        (void)obs;
        (void)obsSize;
        (void)rawActionOut;
        (void)actionSize;
        return false;
#endif
    }

    bool HighTorqueRLInference::isSensorDataFresh(std::string& reason)
    {
        const auto& cfg = core_.config();
        std::shared_lock<std::shared_timed_mutex> lk(mutex_);
        if (!stateReceived_ || !imuReceived_ || lastStateTime_.isZero() || lastImuTime_.isZero())
        {
            reason = "waiting for initial rbt_state/imu";
            return false;
        }
        ros::Time now = ros::Time::now();
        double stateAge = (now - lastStateTime_).toSec();
        double imuAge = (now - lastImuTime_).toSec();
        if (stateAge > cfg.stateTimeout)
        {
            std::ostringstream oss;
            oss << "rbt_state stale (" << stateAge << " s > " << cfg.stateTimeout << " s)";
            reason = oss.str();
            return false;
        }
        if (imuAge > cfg.stateTimeout)
        {
            std::ostringstream oss;
            oss << "imu stale (" << imuAge << " s > " << cfg.stateTimeout << " s)";
            reason = oss.str();
            return false;
        }
        for (int i = 0; i < cfg.numActions; ++i)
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
        if (!core_.config().allowRealOutput)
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

        core_.resetToNotReady();
        safetyTripped_.store(false);
        directMotorMode_.store(DIRECT_RELAXED);
        outputEnabled_ = true;

        ROS_WARN("Command output ENABLED (REAL). Dry-run preview cleared; state -> NOT_READY. "
                 "Trigger reset (P / Joy X / control_cmd 'reset') from measured pose before STANDBY/RUNNING.");
    }

    void HighTorqueRLInference::disableRealOutput()
    {
        bool wasActiveDirect = (directMotorMode_.load() == DIRECT_ACTIVE);
        core_.resetToNotReady();
        outputEnabled_ = false;
        if (wasActiveDirect)
        {
            {
                std::lock_guard<std::mutex> dlk(dampingMutex_);
                dampingUntil_ = ros::Time::now() + ros::Duration(0.3);
            }
            directMotorMode_.store(DIRECT_DAMPING);
        }
        else
        {
            directMotorMode_.store(DIRECT_RELAXED);
        }
        ROS_INFO("Command output DISABLED. Switched to DRY-RUN mode (state -> NOT_READY).");
    }

    void HighTorqueRLInference::beginReset()
    {
        syncSensorToCore();
        int maxDeltaIdx = 0;
        double maxDelta = 0.0;
        double duration = core_.beginReset(ros::Time::now().toSec(), &maxDeltaIdx, &maxDelta);

        const auto& cfg = core_.config();
        const char* maxJointName = (maxDeltaIdx < static_cast<int>(cfg.jointNames.size()))
                                       ? cfg.jointNames[static_cast<size_t>(maxDeltaIdx)].c_str()
                                       : "unknown";
        if (outputEnabled_)
        {
            setDirectMotorTarget(core_.resetStartPos());
            ROS_INFO("State transition -> RESETTING (REAL OUTPUT, %.2f s smoothstep, max_delta=%.3f rad on %s: %.3f -> %.3f).",
                     duration, maxDelta, maxJointName,
                     core_.resetStartPos()[static_cast<size_t>(maxDeltaIdx)],
                     core_.resetTargetPos()[static_cast<size_t>(maxDeltaIdx)]);
        }
        else
        {
            ROS_INFO("State transition -> RESETTING (DRY RUN preview, %.2f s smoothstep, max_delta=%.3f rad on %s; motors stay RELAXED).",
                     duration, maxDelta, maxJointName);
        }
    }

    void HighTorqueRLInference::toggleRunning()
    {
        if (core_.state() == PolicyState::STANDBY)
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
            core_.toggleRunning();
            ROS_INFO("State transition: STANDBY -> RUNNING (%s).",
                     outputEnabled_ ? "REAL OUTPUT" : "DRY RUN");
        }
        else if (core_.state() == PolicyState::RUNNING)
        {
            core_.toggleRunning();
            ROS_INFO("State transition: RUNNING -> STANDBY (%s).",
                     outputEnabled_ ? "REAL OUTPUT" : "DRY RUN");
        }
        else
        {
            ROS_WARN("Policy requires completed reset (STANDBY). Current state: %s. "
                     "Trigger reset first (P / Joy X / control_cmd 'reset').",
                     policyStateToString(core_.state()));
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
            ROS_WARN("Space pressed: damping stop and exiting inference node...");
            if (directMotorMode_.load() == DIRECT_ACTIVE)
            {
                std::lock_guard<std::mutex> dlk(dampingMutex_);
                dampingUntil_ = ros::Time(0);
                directMotorMode_.store(DIRECT_DAMPING);
            }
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

        if (core_.state() == PolicyState::RUNNING)
        {
            Eigen::Vector3d cmd = core_.command();
            bool velChanged = true;
            switch (key)
            {
                case 'w': case 'W': cmd[0] += 0.1; break;
                case 's': case 'S': cmd[0] -= 0.1; break;
                case 'a': case 'A': cmd[1] += 0.1; break;
                case 'd': case 'D': cmd[1] -= 0.1; break;
                case 'q': case 'Q': cmd[2] += 0.1; break;
                case 'e': case 'E': cmd[2] -= 0.1; break;
                case 'x': case 'X': cmd.setZero(); break;
                default: velChanged = false; break;
            }
            if (velChanged)
            {
                core_.setCommand(cmd[0], cmd[1], cmd[2]);
                lastCmdVelTime_ = ros::Time::now();
                const auto& clamped = core_.command();
                ROS_INFO("Velocity command: vx=%.2f, vy=%.2f, dyaw=%.2f",
                         clamped[0], clamped[1], clamped[2]);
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
            if (core_.state() == PolicyState::STANDBY)
            {
                toggleRunning();
            }
            else if (core_.state() != PolicyState::RUNNING)
            {
                ROS_WARN("control_cmd 'run' ignored in state %s (reset to STANDBY first).",
                         policyStateToString(core_.state()));
            }
        }
        else if (cmd == "standby")
        {
            if (core_.state() == PolicyState::RUNNING)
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

        bool startPressed = (joyBtnStart_ >= 0 && joyBtnStart_ < static_cast<int>(joyMsg_.buttons.size())) &&
                            (joyMsg_.buttons[static_cast<size_t>(joyBtnStart_)] == 1);
        bool xPressed = (joyBtnX_ >= 0 && joyBtnX_ < static_cast<int>(joyMsg_.buttons.size())) &&
                        (joyMsg_.buttons[static_cast<size_t>(joyBtnX_)] == 1);
        bool aPressed = (joyBtnA_ >= 0 && joyBtnA_ < static_cast<int>(joyMsg_.buttons.size())) &&
                        (joyMsg_.buttons[static_cast<size_t>(joyBtnA_)] == 1);
        bool backPressed = (joyBtnBack_ >= 0 && joyBtnBack_ < static_cast<int>(joyMsg_.buttons.size())) &&
                           (joyMsg_.buttons[static_cast<size_t>(joyBtnBack_)] == 1);

        // BACK 急停阻尼停机并退出节点（不设防抖，随时即时响应）
        if (backPressed)
        {
            prevJoyBtnStart_ = startPressed;
            prevJoyBtnX_ = xPressed;
            prevJoyBtnA_ = aPressed;
            joyPrevInitialized_ = true;
            ROS_WARN("Joystick BACK pressed: damping stop and exiting inference node...");
            if (directMotorMode_.load() == DIRECT_ACTIVE)
            {
                std::lock_guard<std::mutex> dlk(dampingMutex_);
                dampingUntil_ = ros::Time(0);
                directMotorMode_.store(DIRECT_DAMPING);
            }
            quit_.store(true);
            return;
        }

        if (!joyPrevInitialized_)
        {
            prevJoyBtnStart_ = startPressed;
            prevJoyBtnX_ = xPressed;
            prevJoyBtnA_ = aPressed;
            joyPrevInitialized_ = true;
            return;
        }

        const bool startRising = startPressed && !prevJoyBtnStart_;
        const bool xRising = xPressed && !prevJoyBtnX_;
        const bool aRising = aPressed && !prevJoyBtnA_;

        prevJoyBtnStart_ = startPressed;
        prevJoyBtnX_ = xPressed;
        prevJoyBtnA_ = aPressed;

        if ((ros::Time::now() - lastTrigger).toSec() > 0.5)
        {
            if (startRising)
            {
                lastTrigger = ros::Time::now();
                enableRealOutput();
                return;
            }
            if (xRising)
            {
                lastTrigger = ros::Time::now();
                beginReset();
                return;
            }
            if (aRising)
            {
                lastTrigger = ros::Time::now();
                toggleRunning();
                return;
            }
        }

        const auto& cfg = core_.config();
        if (cfg.joyVelEnable && core_.state() == PolicyState::RUNNING &&
            (lastCmdVelTime_.isZero() || (ros::Time::now() - lastCmdVelTime_).toSec() > 0.5))
        {
            auto dz = [](double v) { return (std::abs(v) < 0.08) ? 0.0 : v; };
            double sx = (joyVelXAxis_ >= 0 && joyVelXAxis_ < static_cast<int>(joyMsg_.axes.size()))
                            ? dz(joyMsg_.axes[static_cast<size_t>(joyVelXAxis_)])
                            : 0.0;
            double sy = (joyVelYAxis_ >= 0 && joyVelYAxis_ < static_cast<int>(joyMsg_.axes.size()))
                            ? dz(joyMsg_.axes[static_cast<size_t>(joyVelYAxis_)])
                            : 0.0;
            double syaw = (joyVelYawAxis_ >= 0 && joyVelYawAxis_ < static_cast<int>(joyMsg_.axes.size()))
                              ? dz(joyMsg_.axes[static_cast<size_t>(joyVelYawAxis_)])
                              : 0.0;
            double vx = (sx >= 0.0) ? (sx * cfg.cmdVelXMax) : (-sx * cfg.cmdVelXMin);
            double vy = (sy >= 0.0) ? (sy * cfg.cmdVelYMax) : (-sy * cfg.cmdVelYMin);
            double vyaw = (syaw >= 0.0) ? (syaw * cfg.cmdVelYawMax) : (-syaw * cfg.cmdVelYawMin);
            core_.setCommand(vx, vy, vyaw);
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
        quat_ = Eigen::Quaterniond(msg->orientation.w, msg->orientation.x, msg->orientation.y, msg->orientation.z);
        if (quat_.squaredNorm() > 1e-12)
        {
            Eigen::Quaterniond qNorm = quat_.normalized();
            projectedGravity_ = qNorm.conjugate() * Eigen::Vector3d(0.0, 0.0, -1.0);
        }
        else
        {
            projectedGravity_ = Eigen::Vector3d(0.0, 0.0, -1.0);
        }
        baseAngVel_[0] = msg->angular_velocity.x;
        baseAngVel_[1] = msg->angular_velocity.y;
        baseAngVel_[2] = msg->angular_velocity.z;
        lastImuTime_ = ros::Time::now();
        imuReceived_ = true;
    }

    void HighTorqueRLInference::cmdVelCallback(const geometry_msgs::Twist::ConstPtr& msg)
    {
        if (!std::isfinite(msg->linear.x) || !std::isfinite(msg->linear.y) || !std::isfinite(msg->angular.z))
        {
            return;
        }
        core_.setCommand(msg->linear.x, msg->linear.y, msg->angular.z);
        lastCmdVelTime_ = ros::Time::now();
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
        const auto& cfg = core_.config();
        std::unique_ptr<KeyboardInput> keyboard;
        if (cfg.enableKeyboard)
        {
            keyboard = std::make_unique<KeyboardInput>();
        }

        ROS_INFO("Ready. Backend: direct_sdk (livelybot_serial) | Mode: %s | State: NOT_READY",
                 outputEnabled_ ? "REAL OUTPUT" : "DRY RUN (output OFF)");
        ROS_INFO("  Joystick : START=enable real output, X=reset->STANDBY, "
                 "A=STANDBY<->RUNNING, BACK=damping stop & exit");
        if (keyboard && keyboard->isActive())
        {
            ROS_INFO("  Keyboard : 9=enable real output, P=reset->STANDBY, R=STANDBY<->RUNNING, "
                     "W/S/A/D/Q/E/X=cmd_vel, Space/Ctrl+C=damping stop & exit (0=disarm to dry-run)");
            ROS_INFO("  Dry seq  : P -> wait -> R (no 9). Real seq: 9 -> P -> wait -> R. Space: E-stop & exit.");
        }
        else
        {
            ROS_INFO("  Topic cmd: rostopic pub -1 %s/control_cmd std_msgs/String \"data: 'reset'\" "
                     "(enable|disable|reset|run|standby|toggle|stop)",
                     nh_->getNamespace().c_str());
        }

        if (!outputEnabled_ && cfg.autoDryRun)
        {
            ROS_INFO("auto_dry_run=true: starting automatic dry-run reset preview...");
            beginReset();
        }

        ros::Rate rate(cfg.rlCtrlFreq);
        ros::Time lastTrigger(0);

        auto inferCb = [this](const float* obs, int obsSize, float* rawOut, int actionSize) {
            return this->runRknnInference(obs, obsSize, rawOut, actionSize);
        };

        while (ros::ok() && !quit_.load())
        {
            ros::spinOnce();

            if (safetyTripped_.exchange(false))
            {
                ROS_ERROR("PD safety protection tripped! Disarming to DRY-RUN (NOT_READY).");
                core_.resetToNotReady();
                outputEnabled_ = false;
            }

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

            publishDirectRobotState();
            monitorPub_.publishEnable(outputEnabled_, policyStateToString(core_.state()), core_.command());

            if (core_.state() == PolicyState::NOT_READY)
            {
                rate.sleep();
                continue;
            }

            syncSensorToCore();
            PolicyStepResult res = core_.step(ros::Time::now().toSec(), inferCb);

            if (res.nonFiniteError)
            {
                ROS_ERROR_THROTTLE(1.0, "PolicyCore step produced non-finite target; disarming/skipping.");
                if (outputEnabled_)
                {
                    disableRealOutput();
                }
                else if (core_.state() == PolicyState::RESETTING)
                {
                    core_.resetToNotReady();
                }
                rate.sleep();
                continue;
            }

            if (res.hasTarget)
            {
                const char* stateLabel = policyStateToString(res.state);
                if (outputEnabled_)
                {
                    monitorPub_.publishTarget(res.targetRbtPos, stateLabel);
                    setDirectMotorTarget(res.targetRbtPos);
                }
                else
                {
                    monitorPub_.publishPreview(res.targetRbtPos, stateLabel);
                }
            }

            if (res.resetCompleted)
            {
                ROS_INFO("Reset interpolation complete (%.2f s). State transition: RESETTING -> STANDBY (%s).",
                         core_.effectiveResetDuration(), outputEnabled_ ? "REAL OUTPUT" : "DRY RUN");
                if (!outputEnabled_ && cfg.autoDryRun)
                {
                    core_.toggleRunning();
                    ROS_INFO("auto_dry_run=true: State transition: STANDBY -> RUNNING (DRY RUN).");
                }
            }

            rate.sleep();
        }

        keyboard.reset();

        if (ros::ok())
        {
            monitorPub_.publishEnable(false, "STOPPED", Eigen::Vector3d::Zero());
            ros::spinOnce();
        }
        stopControlAndDamp();
    }

} // namespace hightorque_rl_inference
