#ifndef HIGHTORQUE_RL_INFERENCE_MONITOR_PUBLISHER_H
#define HIGHTORQUE_RL_INFERENCE_MONITOR_PUBLISHER_H

#include <Eigen/Dense>
#include <ros/ros.h>
#include <sensor_msgs/JointState.h>
#include <string>
#include <vector>

namespace hightorque_rl_inference
{

/**
 * @brief Telemetry-only publisher for the read-only web joint monitor.
 *        仅用于只读关节监控的遥测发布器：绝不创建任何电机控制命令发布者。
 *
 * Published topics (under topicPrefix, default "/hightorque_rl/monitor"):
 * - <prefix>/target         : Real output target joint positions (output_enabled == true)
 * - <prefix>/dry_run_target : Dry-run preview target joint positions (output_enabled == false)
 * - <prefix>/enable         : Enable status per joint (position[i] = 1.0/0.0),
 *                             controller state in header.frame_id,
 *                             and active velocity command [vx, vy, dyaw] in velocity[0..2].
 */
class MonitorPublisher
{
public:
    void init(ros::NodeHandle& nh,
              const std::string& topicPrefix,
              const std::vector<std::string>& jointNames)
    {
        std::string prefix = topicPrefix;
        while (!prefix.empty() && prefix.back() == '/')
        {
            prefix.pop_back();
        }
        if (prefix.empty())
        {
            prefix = "/hightorque_rl/monitor";
        }

        jointNames_ = jointNames;
        targetPub_ = nh.advertise<sensor_msgs::JointState>(prefix + "/target", 20);
        previewPub_ = nh.advertise<sensor_msgs::JointState>(prefix + "/dry_run_target", 20);
        enablePub_ = nh.advertise<sensor_msgs::JointState>(prefix + "/enable", 20);
        initialized_ = true;

        ROS_INFO("Monitor telemetry topics: %s/{target, dry_run_target, enable}", prefix.c_str());
    }

    void publishEnable(bool outputEnabled,
                       const std::string& stateName,
                       const Eigen::Vector3d& cmdVel)
    {
        if (!initialized_)
        {
            return;
        }
        sensor_msgs::JointState msg;
        msg.header.stamp = ros::Time::now();
        msg.header.frame_id = stateName;
        msg.name = jointNames_;
        msg.position.assign(jointNames_.size(), outputEnabled ? 1.0 : 0.0);
        msg.velocity = {cmdVel[0], cmdVel[1], cmdVel[2]};
        enablePub_.publish(msg);
    }

    void publishTarget(const std::vector<double>& targetPositions,
                       const std::string& stateName)
    {
        if (!initialized_)
        {
            return;
        }
        targetPub_.publish(buildTargetMsg(targetPositions, stateName));
    }

    void publishPreview(const std::vector<double>& targetPositions,
                        const std::string& stateName)
    {
        if (!initialized_)
        {
            return;
        }
        previewPub_.publish(buildTargetMsg(targetPositions, stateName));
    }

private:
    sensor_msgs::JointState buildTargetMsg(const std::vector<double>& targetPositions,
                                           const std::string& stateName) const
    {
        sensor_msgs::JointState msg;
        msg.header.stamp = ros::Time::now();
        msg.header.frame_id = stateName;
        msg.name = jointNames_;
        msg.position = targetPositions;
        msg.velocity.assign(targetPositions.size(), 0.0);
        return msg;
    }

    bool initialized_{false};
    std::vector<std::string> jointNames_;
    ros::Publisher targetPub_;
    ros::Publisher previewPub_;
    ros::Publisher enablePub_;
};

} // namespace hightorque_rl_inference

#endif // HIGHTORQUE_RL_INFERENCE_MONITOR_PUBLISHER_H
