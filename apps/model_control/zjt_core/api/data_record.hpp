// Copyright (c) 2026 Jintao Zhang
// Author: Jintao Zhang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

// api/data_record.hpp
#ifndef ZJT_PI_CONTROL_DATA_RECORD_HPP
#define ZJT_PI_CONTROL_DATA_RECORD_HPP

#include <ctime>
#include <fstream>
#include <string>
#include <sys/stat.h>
#include <vector>

namespace zjt_pi
{
    inline void writeControllerDataCsv(const std::vector<double> &data,
                                       const std::string &log_dir = "data_log")
    {
        if (data.empty())
            return;

        mkdir(log_dir.c_str(), 0755);

        const std::time_t now = std::time(nullptr);
        const std::tm local_time = *std::localtime(&now);
        char timestamp[32];
        std::strftime(timestamp, sizeof(timestamp),
                      "%Y%m%d_%H_%M_%S", &local_time);

        std::ofstream file(log_dir + "/" + timestamp + ".csv",
                           std::ios::out);
        if (!file.is_open())
            return;

        constexpr int kRecordColumns = 181;
        std::vector<std::string> header;

        const char *torso_group[3] = {"pos", "vel", "acc"};
        const char *torso_fields[3][6] = {
            {"x", "y", "z", "roll", "pitch", "yaw"},
            {"vx", "vy", "vz", "wx", "wy", "wz"},
            {"ax", "ay", "az", "alpha_x", "alpha_y", "alpha_z"}};
        for (int p = 0; p < 2; ++p)
        {
            const char *prefix = p == 0 ? "actual" : "target";
            for (int g = 0; g < 3; ++g)
                for (int i = 0; i < 6; ++i)
                    header.push_back(std::string(prefix) + "_torso_" +
                                     torso_group[g] + "_" + torso_fields[g][i]);
        }

        const char *right_joints[6] = {
            "r_hip_pitch", "r_hip_roll", "r_thigh",
            "r_calf", "r_ankle_pitch", "r_ankle_roll"};
        const char *left_joints[6] = {
            "l_hip_pitch", "l_hip_roll", "l_thigh",
            "l_calf", "l_ankle_pitch", "l_ankle_roll"};
        const char *leg_fields[4] = {"pos", "vel", "acc", "tau"};

        auto add_leg_header = [&](const char *prefix,
                                  const char *const joints[6])
        {
            for (int f = 0; f < 4; ++f)
                for (int j = 0; j < 6; ++j)
                    header.push_back(std::string(prefix) + "_" + joints[j] +
                                     "_" + leg_fields[f]);
        };
        add_leg_header("actual", right_joints);
        add_leg_header("target", right_joints);
        add_leg_header("actual", left_joints);
        add_leg_header("target", left_joints);

        const char *foot_axes[3] = {"x", "y", "z"};
        const char *side_names[2] = {"r", "l"};
        for (int s = 0; s < 2; ++s)
        {
            for (int p = 0; p < 2; ++p)
            {
                const char *prefix = p == 0 ? "actual" : "target";
                for (int a = 0; a < 3; ++a)
                    header.push_back(std::string(prefix) + "_" +
                                     side_names[s] + "_foot_pos_" + foot_axes[a]);
            }
        }

        for (int s = 0; s < 2; ++s)
        {
            for (int p = 0; p < 2; ++p)
            {
                const char *prefix = p == 0 ? "actual" : "target";
                for (int a = 0; a < 3; ++a)
                    header.push_back(std::string(prefix) + "_" +
                                     side_names[s] + "_foot_vel_" + foot_axes[a]);
            }
        }

        for (int s = 0; s < 2; ++s)
            for (int a = 0; a < 3; ++a)
                header.push_back(std::string("actual_") + side_names[s] +
                                 "_foot_force_" + foot_axes[a]);

        header.push_back("actual_r_foot_contact");
        header.push_back("actual_l_foot_contact");
        header.push_back("contact_state");

        const char *ui_names[16] = {
            "command", "desired_vx", "desired_vy", "desired_wz",
            "desired_x", "desired_y", "desired_z",
            "desired_roll", "desired_pitch", "desired_yaw",
            "desired_rfoot_x", "desired_rfoot_y", "desired_rfoot_z",
            "desired_lfoot_x", "desired_lfoot_y", "desired_lfoot_z"};
        for (int i = 0; i < 16; ++i)
            header.push_back(std::string("ui_") + ui_names[i]);

        for (size_t i = 0; i < header.size(); ++i)
        {
            if (i > 0)
                file << ',';
            file << header[i];
        }
        file << '\n';

        const size_t row_count =
            data.size() / static_cast<size_t>(kRecordColumns);
        for (size_t row = 0; row < row_count; ++row)
        {
            for (int col = 0; col < kRecordColumns; ++col)
            {
                if (col > 0)
                    file << ',';
                file << data[row * kRecordColumns + col];
            }
            file << '\n';
        }
    }
} // namespace zjt_pi

#endif // ZJT_PI_CONTROL_DATA_RECORD_HPP
