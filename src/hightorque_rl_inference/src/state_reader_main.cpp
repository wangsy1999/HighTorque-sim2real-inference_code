/**
 * @file state_reader_main.cpp
 * @brief Read-only motor state reader node for HighTorque Mini Pi (livelybot_serial).
 *        纯只读电机状态读取节点：仅通过 send_get_motor_state_cmd() 读取反馈并发布
 *        /hightorque_rl/monitor/state 与 /hightorque_rl/monitor/enable，绝不下发任何力矩指令。
 */

#include "hightorque_rl_inference/monitor_publisher.h"

#include <Eigen/Dense>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <ros/package.h>
#include <ros/ros.h>
#include <sensor_msgs/JointState.h>
#include <signal.h>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>
#include <yaml-cpp/yaml.h>

#if __has_include("hardware/robot.h")
#include "hardware/robot.h"
#elif __has_include("livelybot_serial/hardware/robot.h")
#include "livelybot_serial/hardware/robot.h"
#else
#include "robot.h"
#endif

namespace
{

std::atomic<bool> g_quit{false};
std::atomic<bool> g_teardownDone{false};

void signalHandler(int)
{
    g_quit.store(true);
}

void startTeardownWatchdog(int timeoutMs)
{
    g_teardownDone.store(false);
    std::thread([timeoutMs]() {
        const int steps = std::max(1, timeoutMs / 10);
        for (int i = 0; i < steps; ++i)
        {
            if (g_teardownDone.load())
            {
                return;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        if (!g_teardownDone.load())
        {
            std::fprintf(stderr,
                         "\n[WARN] state_reader teardown timed out after %.1f s; forcing clean exit.\n",
                         static_cast<double>(timeoutMs) / 1000.0);
            std::fflush(stdout);
            std::fflush(stderr);
            _exit(0);
        }
    }).detach();
}

std::vector<std::string> defaultJointNames(int count)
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

} // namespace

int main(int argc, char** argv)
{
    ros::init(argc, argv, "hightorque_state_reader_node", ros::init_options::NoSigintHandler);
    ros::NodeHandle nh("~");

    signal(SIGINT, signalHandler);
    signal(SIGTERM, signalHandler);

    int numActions = 12;
    double rateHz = 50.0;
    std::string monitorTopicPrefix = "/hightorque_rl/monitor";
    std::string rbtStateTopic = "/hightorque_rl/monitor/state";
    std::vector<int> motorDirection = {1, 1, -1, -1, 1, 1, -1, 1, -1, 1, -1, 1};
    std::vector<int> mapIndex = {5, 4, 3, 2, 1, 0, 11, 10, 9, 8, 7, 6};
    std::vector<double> urdfOffset = {-0.25, 0.00, 0.00, 0.65, -0.40, 0.00,
                                      -0.25, 0.00, 0.00, 0.65, -0.40, 0.00};
    std::vector<std::string> jointNames;

    std::string pkgPath = ros::package::getPath("hightorque_rl_inference");
    std::string configFile = pkgPath + "/config_example.yaml";
    nh.param<std::string>("config_file", configFile, configFile);
    nh.param<double>("rate", rateHz, rateHz);

    try
    {
        YAML::Node config = YAML::LoadFile(configFile);
        numActions = config["num_actions"].as<int>(numActions);
        monitorTopicPrefix = config["monitor_topic_prefix"].as<std::string>(monitorTopicPrefix);
        rbtStateTopic = config["rbt_state_topic"].as<std::string>(rbtStateTopic);
        if (config["motor_direction"])
        {
            motorDirection = config["motor_direction"].as<std::vector<int>>();
        }
        if (config["map_index"])
        {
            mapIndex = config["map_index"].as<std::vector<int>>();
        }
        if (config["urdf_dof_pos_offset"])
        {
            urdfOffset = config["urdf_dof_pos_offset"].as<std::vector<double>>();
        }
        if (config["joint_names"])
        {
            jointNames = config["joint_names"].as<std::vector<std::string>>();
        }
    }
    catch (const YAML::Exception& e)
    {
        ROS_WARN("state_reader YAML parse warning (%s); using built-in Mini Pi defaults.", e.what());
    }

    nh.getParam("monitor_topic_prefix", monitorTopicPrefix);
    nh.getParam("rbt_state_topic", rbtStateTopic);

    if (rateHz <= 1.0)
    {
        rateHz = 50.0;
    }
    if (jointNames.size() != static_cast<size_t>(numActions))
    {
        jointNames = defaultJointNames(numActions);
    }
    if (motorDirection.size() != static_cast<size_t>(numActions))
    {
        motorDirection.assign(static_cast<size_t>(numActions), 1);
    }
    if (urdfOffset.size() != static_cast<size_t>(numActions))
    {
        urdfOffset.assign(static_cast<size_t>(numActions), 0.0);
    }
    if (mapIndex.size() != static_cast<size_t>(numActions))
    {
        mapIndex.resize(static_cast<size_t>(numActions));
        for (int i = 0; i < numActions; ++i)
        {
            mapIndex[static_cast<size_t>(i)] = i;
        }
    }

    ros::Publisher rbtStatePub = nh.advertise<sensor_msgs::JointState>(rbtStateTopic, 20);
    hightorque_rl_inference::MonitorPublisher monitorPub;
    monitorPub.init(nh, monitorTopicPrefix, jointNames);

    ROS_INFO("[state_reader] Opening livelybot_serial::robot in READ-ONLY mode (config: %s)...",
             configFile.c_str());
    auto rb = std::make_shared<livelybot_serial::robot>();
    if (rb->Motors.size() < static_cast<size_t>(numActions))
    {
        ROS_ERROR("[state_reader] Detected %zu motors, expected at least %d.",
                  rb->Motors.size(), numActions);
        startTeardownWatchdog(1500);
        ros::shutdown();
        rb.reset();
        g_teardownDone.store(true);
        return -1;
    }

    for (int i = 0; i < numActions; ++i)
    {
        int mIdx = mapIndex[static_cast<size_t>(i)];
        if (mIdx < 0 || mIdx >= static_cast<int>(rb->Motors.size()))
        {
            ROS_ERROR("[state_reader] Invalid map_index[%d]=%d (total motors=%zu).",
                      i, mIdx, rb->Motors.size());
            startTeardownWatchdog(1500);
            ros::shutdown();
            rb.reset();
            g_teardownDone.store(true);
            return -1;
        }
    }

    ROS_INFO("[state_reader] Publishing read-only joint states to %s @ %.1f Hz (motors RELAXED).",
             rbtStateTopic.c_str(), rateHz);

    ros::Rate rate(rateHz);
    sensor_msgs::JointState stateMsg;
    stateMsg.name = jointNames;
    stateMsg.position.resize(static_cast<size_t>(numActions), 0.0);
    stateMsg.velocity.resize(static_cast<size_t>(numActions), 0.0);
    stateMsg.effort.resize(static_cast<size_t>(numActions), 0.0);
    const Eigen::Vector3d zeroCmd = Eigen::Vector3d::Zero();

    while (ros::ok() && !g_quit.load())
    {
        // 纯只读查询反馈，不下发任何位置/力矩控制命令
        rb->send_get_motor_state_cmd();

        bool allValid = true;
        for (int i = 0; i < numActions; ++i)
        {
            size_t idx = static_cast<size_t>(i);
            int mIdx = mapIndex[idx];
            auto* ms = rb->Motors[static_cast<size_t>(mIdx)]->get_current_motor_state();
            if (!std::isfinite(ms->position) || std::abs(ms->position) > 900.0f)
            {
                allValid = false;
                break;
            }
            stateMsg.position[idx] = static_cast<double>(ms->position) * motorDirection[idx] - urdfOffset[idx];
            stateMsg.velocity[idx] = static_cast<double>(ms->velocity) * motorDirection[idx];
            stateMsg.effort[idx] = static_cast<double>(ms->torque) * motorDirection[idx];
        }

        if (allValid)
        {
            stateMsg.header.stamp = ros::Time::now();
            rbtStatePub.publish(stateMsg);
        }
        monitorPub.publishEnable(false, "IDLE_MONITOR", zeroCmd);

        ros::spinOnce();
        rate.sleep();
    }

    ROS_INFO("[state_reader] Releasing motor serial bus...");
    startTeardownWatchdog(1500);
    ros::shutdown();
    rb.reset();
    g_teardownDone.store(true);
    return 0;
}
