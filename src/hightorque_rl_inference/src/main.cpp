/**
 * @file main.cpp
 * @brief Entry point for HighTorque RL inference node
 *        高擎机电强化学习推理节点入口
 *
 * This file contains the main function that initializes the ROS node and
 * creates the HighTorqueRLInference object. It handles signal interrupts (Ctrl+C)
 * for graceful shutdown with a bounded teardown watchdog so that a blocked
 * livelybot_serial::~robot() / set_stop() thread join can never hang exit.
 *
 * @author 高擎机电 (HighTorque Robotics)
 * @date 2025
 * @copyright Copyright (c) 2025 高擎机电 (HighTorque Robotics)
 */

#include "hightorque_rl_inference/hightorque_rl_inference.h"
#include <atomic>
#include <chrono>
#include <cstdio>
#include <signal.h>
#include <thread>
#include <unistd.h>

std::shared_ptr<hightorque_rl_inference::HighTorqueRLInference> g_demo;
static std::atomic<int> g_signalCount{0};
static std::atomic<bool> g_inTeardown{false};
static std::atomic<bool> g_teardownDone{false};

/**
 * @brief Signal handler for graceful shutdown
 *        优雅关闭的信号处理器
 *
 * @param sig Signal number / 信号编号
 */
void signalHandler(int sig)
{
    int count = g_signalCount.fetch_add(1) + 1;
    if (g_demo)
    {
        g_demo->requestStop();
    }
    if (count >= 2 && g_inTeardown.load())
    {
        // Motors are already damped & zero-torqued; exit immediately if user hits Ctrl+C again.
        _exit(0);
    }
    if (count >= 3)
    {
        _exit(130);
    }
    (void)sig;
}

static void startTeardownWatchdog(int timeoutMs)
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
                         "\n[WARN] livelybot_serial teardown timed out after %.1f s "
                         "(motors already damped & stopped); forcing clean exit.\n",
                         static_cast<double>(timeoutMs) / 1000.0);
            std::fflush(stdout);
            std::fflush(stderr);
            _exit(0);
        }
    }).detach();
}

/**
 * @brief Main entry point
 *        主入口点
 *
 * @param argc Argument count / 参数数量
 * @param argv Argument values / 参数值
 * @return int Exit code / 退出代码
 */
int main(int argc, char** argv)
{
    ROS_INFO("=== Main function started ===");
    ros::init(argc, argv, "hightorque_rl_inference_node", ros::init_options::NoSigintHandler);
    auto nh = std::make_shared<ros::NodeHandle>("~");
    ROS_INFO("ROS node initialized");

    signal(SIGINT, signalHandler);
    signal(SIGTERM, signalHandler);
    ROS_INFO("Signal handlers registered (SIGINT/SIGTERM)");

    g_demo = std::make_shared<hightorque_rl_inference::HighTorqueRLInference>(nh);
    ROS_INFO("HighTorqueRLInference object created");

    if (!g_demo->init())
    {
        ROS_ERROR("Initialization failed!");
        g_inTeardown.store(true);
        g_demo->stopControlAndDamp();
        startTeardownWatchdog(1500);
        g_demo->stopMotors();
        ros::shutdown();
        g_demo.reset();
        g_teardownDone.store(true);
        return -1;
    }
    ROS_INFO("Initialization successful, starting run loop");

    g_demo->run();

    // run() has already restored terminal settings, stopped pdThread_,
    // applied protective damping + zero-torque frame, and released RKNN.
    g_inTeardown.store(true);
    startTeardownWatchdog(1500);

    ROS_INFO("[shutdown 1/3] Sending motor stop (rb_->set_stop)...");
    g_demo->stopMotors();

    ROS_INFO("[shutdown 2/3] Shutting down ROS...");
    ros::shutdown();

    ROS_INFO("[shutdown 3/3] Releasing livelybot_serial::robot (~robot)...");
    g_demo.reset();

    g_teardownDone.store(true);
    ROS_INFO("=== Main function completed ===");
    return 0;
}
