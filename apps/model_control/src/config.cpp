// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#include "pi_model_control_config.h"
#include "pi_common/config_utils.h"

#include <stdexcept>

namespace pi_model_control
{

ModelControlConfig ModelControlConfig::loadFromFile(const std::string& path)
{
    const auto r = pi_common::ConfigReader::fromFile(path);
    ModelControlConfig c;

    r.read("num_actions", c.numActions);
    if (c.numActions != 12)
        throw std::runtime_error("ModelControlConfig requires num_actions == 12 in " + path);
    const size_t n = static_cast<size_t>(c.numActions);

    r.read("control_frequency", c.controlFreq);
    r.read("pd_ctrl_freq", c.pdCtrlFreq);
    if (c.controlFreq <= 0.0 || c.pdCtrlFreq <= 0.0)
        throw std::runtime_error("control_frequency and pd_ctrl_freq must be > 0 in " + path);
    c.urdfPath = r.relPath("urdf_path");

    if (r.has("mit_joint_pd")) r.read("mit_joint_pd", c.mitJointPd);
    r.read("low_level_pd_enable", c.lowLevelPdEnable);
    if (c.mitJointPd && c.lowLevelPdEnable)
        throw std::runtime_error("mit_joint_pd and low_level_pd_enable are mutually exclusive");
    r.readVec("low_level_kp", c.lowLevelKp, n);
    r.readVec("low_level_kd", c.lowLevelKd, n);
    r.readVec("torque_limit", c.torqueLimit, n);

    const auto cmd = r.sub("commands");
    cmd.readRange("lin_vel_x", c.cmdVelXMin, c.cmdVelXMax);
    cmd.readRange("lin_vel_y", c.cmdVelYMin, c.cmdVelYMax);
    cmd.readRange("ang_vel_z", c.cmdVelYawMin, c.cmdVelYawMax);

    const auto hw = r.sub("hardware");
    c.robotParamPath = hw.relPath("robot_param_path");
    hw.read("joy_device", c.joyDevice);
    hw.readVec("map_index", c.mapIndex, n);
    hw.readVec("motor_direction", c.motorDirection, n);
    hw.read("stop_kd", c.protectKd);
    hw.read("damping_duration_s", c.dampingDuration);
    hw.read("protection_kd", c.protectionKd);
    hw.read("protection_duration_s", c.protectionDuration);
    hw.read("tilt_protect_enable", c.tiltProtectEnable);
    hw.read("max_tilt_rad", c.maxTiltRad);
    hw.read("fault_protect_enable", c.faultProtectEnable);
    hw.readVec("joint_position_lower", c.jointPosLower, n);
    hw.readVec("joint_position_upper", c.jointPosUpper, n);
    hw.read("startup_timeout_s", c.startupTimeout);
    c.stateTimeout = hw.get<double>("state_timeout_ms") / 1000.0;

    const auto rt = r.sub("runtime");
    rt.read("dry_run", c.dryRun);
    rt.read("allow_real_output", c.allowRealOutput);
    rt.read("enable_keyboard", c.enableKeyboard);
    rt.read("enable_joystick", c.enableJoystick);
    rt.read("record_csv", c.recordCsv);
    rt.read("csv_log_dir", c.csvLogDir);
    rt.read("monitor_host", c.monitorHost);
    rt.readPort("monitor_port", c.monitorPort);
    rt.readPort("cmd_port", c.cmdPort);
    rt.readPort("imu_udp_port", c.imuUdpPort);
    rt.readPort("bus_ctrl_port", c.busCtrlPort);

    return c;
}

} // namespace pi_model_control
