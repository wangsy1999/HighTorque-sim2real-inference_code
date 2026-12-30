// Copyright (c) 2026 Jintao Zhang
// Author: Jintao Zhang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

// Header-only URDF -> pinocchio::Model builder using Boost.PropertyTree.
// Eliminates runtime dependency on libpinocchio_parsers.so, libcoal.so,
// liburdfdom, libassimp, and liboctomap across both x86_64 and ARM64.
#pragma once

#include <pinocchio/multibody/model.hpp>

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <boost/property_tree/ptree.hpp>
#include <boost/property_tree/xml_parser.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace zjt_urdf
{
namespace detail
{

inline Eigen::Vector3d parseVec3(const std::string& text,
                                 const Eigen::Vector3d& fallback = Eigen::Vector3d::Zero())
{
    if (text.empty()) return fallback;
    std::istringstream iss(text);
    Eigen::Vector3d v = fallback;
    if (!(iss >> v[0] >> v[1] >> v[2])) return fallback;
    return v;
}

inline Eigen::Matrix3d rpyToRot(const Eigen::Vector3d& rpy)
{
    return (Eigen::AngleAxisd(rpy[2], Eigen::Vector3d::UnitZ()) *
            Eigen::AngleAxisd(rpy[1], Eigen::Vector3d::UnitY()) *
            Eigen::AngleAxisd(rpy[0], Eigen::Vector3d::UnitX()))
        .toRotationMatrix();
}

inline pinocchio::SE3 parseOrigin(const boost::property_tree::ptree& parent)
{
    const auto opt = parent.get_child_optional("origin");
    if (!opt) return pinocchio::SE3::Identity();
    const Eigen::Vector3d xyz = parseVec3(opt->get<std::string>("<xmlattr>.xyz", ""), Eigen::Vector3d::Zero());
    const Eigen::Vector3d rpy = parseVec3(opt->get<std::string>("<xmlattr>.rpy", ""), Eigen::Vector3d::Zero());
    return pinocchio::SE3(rpyToRot(rpy), xyz);
}

inline pinocchio::Inertia parseInertia(const boost::property_tree::ptree& linkNode)
{
    const auto opt = linkNode.get_child_optional("inertial");
    if (!opt) return pinocchio::Inertia::Zero();

    const double mass = opt->get<double>("mass.<xmlattr>.value", 0.0);
    if (mass <= 0.0) return pinocchio::Inertia::Zero();

    const pinocchio::SE3 origin = parseOrigin(*opt);
    Eigen::Matrix3d I = Eigen::Matrix3d::Zero();
    if (const auto in = opt->get_child_optional("inertia"))
    {
        const double ixx = in->get<double>("<xmlattr>.ixx", 0.0);
        const double ixy = in->get<double>("<xmlattr>.ixy", 0.0);
        const double ixz = in->get<double>("<xmlattr>.ixz", 0.0);
        const double iyy = in->get<double>("<xmlattr>.iyy", 0.0);
        const double iyz = in->get<double>("<xmlattr>.iyz", 0.0);
        const double izz = in->get<double>("<xmlattr>.izz", 0.0);
        I << ixx, ixy, ixz,
             ixy, iyy, iyz,
             ixz, iyz, izz;
    }
    const Eigen::Matrix3d I_link = origin.rotation() * I * origin.rotation().transpose();
    return pinocchio::Inertia(mass, origin.translation(), I_link);
}

struct UrdfJoint
{
    std::string name;
    std::string type;
    std::string parentLink;
    std::string childLink;
    pinocchio::SE3 origin = pinocchio::SE3::Identity();
    Eigen::Vector3d axis = Eigen::Vector3d::UnitX();
    double lower = -std::numeric_limits<double>::infinity();
    double upper = std::numeric_limits<double>::infinity();
    double effort = std::numeric_limits<double>::infinity();
    double velocity = std::numeric_limits<double>::infinity();
    double damping = 0.0;
    double friction = 0.0;
};

template <typename JointX, typename JointY, typename JointZ, typename JointUnaligned>
inline pinocchio::JointIndex addCartesianJoint(pinocchio::Model& model,
                                               pinocchio::JointIndex parentJoint,
                                               const Eigen::Vector3d& axis,
                                               const pinocchio::SE3& placement,
                                               const std::string& jointName,
                                               const Eigen::VectorXd& maxEffort,
                                               const Eigen::VectorXd& maxVel,
                                               const Eigen::VectorXd& minCfg,
                                               const Eigen::VectorXd& maxCfg,
                                               const Eigen::VectorXd& friction,
                                               const Eigen::VectorXd& damping)
{
    if (axis.isApprox(Eigen::Vector3d::UnitX()))
    {
        return model.addJoint(parentJoint, JointX(), placement, jointName,
                              maxEffort, maxVel, minCfg, maxCfg, friction, damping);
    }
    if (axis.isApprox(Eigen::Vector3d::UnitY()))
    {
        return model.addJoint(parentJoint, JointY(), placement, jointName,
                              maxEffort, maxVel, minCfg, maxCfg, friction, damping);
    }
    if (axis.isApprox(Eigen::Vector3d::UnitZ()))
    {
        return model.addJoint(parentJoint, JointZ(), placement, jointName,
                              maxEffort, maxVel, minCfg, maxCfg, friction, damping);
    }
    return model.addJoint(parentJoint, JointUnaligned(axis.normalized()), placement, jointName,
                          maxEffort, maxVel, minCfg, maxCfg, friction, damping);
}

inline void parseTreeRecursive(const std::string& linkName,
                               const std::map<std::string, pinocchio::Inertia>& links,
                               const std::map<std::string, std::vector<UrdfJoint>>& childrenByParent,
                               pinocchio::Model& model)
{
    auto it = childrenByParent.find(linkName);
    if (it == childrenByParent.end()) return;

    // Sort children by child link name (matches urdfdom's std::map alphabetical traversal order
    // so joint ordering matches pinocchio::urdf::buildModel identically).
    std::vector<UrdfJoint> sorted = it->second;
    std::sort(sorted.begin(), sorted.end(), [](const UrdfJoint& a, const UrdfJoint& b) {
        return a.childLink < b.childLink;
    });

    for (const auto& j : sorted)
    {
        const pinocchio::FrameIndex parentFrameId = model.getFrameId(linkName, pinocchio::BODY);
        const pinocchio::Frame parentFrame = model.frames[parentFrameId];
        const pinocchio::SE3 jointPlacement = parentFrame.placement * j.origin;
        const auto lit = links.find(j.childLink);
        const pinocchio::Inertia Y = (lit != links.end()) ? lit->second : pinocchio::Inertia::Zero();

        if (j.type == "fixed")
        {
            const pinocchio::FrameIndex fid = model.addFrame(
                pinocchio::Frame(j.name, parentFrame.parentJoint, parentFrameId,
                                 jointPlacement, pinocchio::FIXED_JOINT, Y));
            if (!Y.isZero(0.0))
                model.appendBodyToJoint(parentFrame.parentJoint, Y, jointPlacement);
            model.addBodyFrame(j.childLink, parentFrame.parentJoint, jointPlacement, static_cast<int>(fid));
        }
        else
        {
            pinocchio::JointIndex jid = 0;
            if (j.type == "floating")
            {
                const double inf = std::numeric_limits<double>::infinity();
                Eigen::VectorXd maxEffort = Eigen::VectorXd::Constant(6, inf);
                Eigen::VectorXd maxVel = Eigen::VectorXd::Constant(6, inf);
                Eigen::VectorXd minCfg = Eigen::VectorXd::Constant(7, -inf);
                Eigen::VectorXd maxCfg = Eigen::VectorXd::Constant(7, inf);
                Eigen::VectorXd fric = Eigen::VectorXd::Zero(6);
                Eigen::VectorXd damp = Eigen::VectorXd::Zero(6);
                jid = model.addJoint(parentFrame.parentJoint, pinocchio::JointModelFreeFlyer(),
                                     jointPlacement, j.name, maxEffort, maxVel, minCfg, maxCfg, fric, damp);
            }
            else if (j.type == "revolute")
            {
                Eigen::VectorXd maxEffort(1); maxEffort << j.effort;
                Eigen::VectorXd maxVel(1);    maxVel << j.velocity;
                Eigen::VectorXd minCfg(1);    minCfg << j.lower;
                Eigen::VectorXd maxCfg(1);    maxCfg << j.upper;
                Eigen::VectorXd fric(1);      fric << j.friction;
                Eigen::VectorXd damp(1);      damp << j.damping;
                jid = addCartesianJoint<pinocchio::JointModelRX, pinocchio::JointModelRY,
                                        pinocchio::JointModelRZ, pinocchio::JointModelRevoluteUnaligned>(
                    model, parentFrame.parentJoint, j.axis, jointPlacement, j.name,
                    maxEffort, maxVel, minCfg, maxCfg, fric, damp);
            }
            else if (j.type == "prismatic")
            {
                Eigen::VectorXd maxEffort(1); maxEffort << j.effort;
                Eigen::VectorXd maxVel(1);    maxVel << j.velocity;
                Eigen::VectorXd minCfg(1);    minCfg << j.lower;
                Eigen::VectorXd maxCfg(1);    maxCfg << j.upper;
                Eigen::VectorXd fric(1);      fric << j.friction;
                Eigen::VectorXd damp(1);      damp << j.damping;
                jid = addCartesianJoint<pinocchio::JointModelPX, pinocchio::JointModelPY,
                                        pinocchio::JointModelPZ, pinocchio::JointModelPrismaticUnaligned>(
                    model, parentFrame.parentJoint, j.axis, jointPlacement, j.name,
                    maxEffort, maxVel, minCfg, maxCfg, fric, damp);
            }
            else if (j.type == "continuous")
            {
                Eigen::VectorXd maxEffort(1); maxEffort << j.effort;
                Eigen::VectorXd maxVel(1);    maxVel << j.velocity;
                Eigen::VectorXd minCfg(2);    minCfg << -1.01, -1.01;
                Eigen::VectorXd maxCfg(2);    maxCfg <<  1.01,  1.01;
                Eigen::VectorXd fric(1);      fric << j.friction;
                Eigen::VectorXd damp(1);      damp << j.damping;
                jid = addCartesianJoint<pinocchio::JointModelRUBX, pinocchio::JointModelRUBY,
                                        pinocchio::JointModelRUBZ, pinocchio::JointModelRevoluteUnboundedUnaligned>(
                    model, parentFrame.parentJoint, j.axis, jointPlacement, j.name,
                    maxEffort, maxVel, minCfg, maxCfg, fric, damp);
            }
            else
            {
                throw std::runtime_error("Unsupported URDF joint type '" + j.type + "' for joint " + j.name);
            }

            const pinocchio::FrameIndex jointFrameId = model.addJointFrame(jid, static_cast<int>(parentFrameId));
            const pinocchio::Frame jFrame = model.frames[jointFrameId];
            if (!Y.isZero(0.0))
                model.appendBodyToJoint(jFrame.parentJoint, Y, jFrame.placement);
            model.addBodyFrame(j.childLink, jFrame.parentJoint, jFrame.placement, static_cast<int>(jointFrameId));
        }

        parseTreeRecursive(j.childLink, links, childrenByParent, model);
    }
}

} // namespace detail

inline void buildModel(const std::string& filename, pinocchio::Model& model)
{
    boost::property_tree::ptree pt;
    try
    {
        boost::property_tree::read_xml(filename, pt);
    }
    catch (const std::exception& e)
    {
        throw std::runtime_error("Failed to read URDF '" + filename + "': " + e.what());
    }

    const auto& robot = pt.get_child("robot");
    const std::string robotName = robot.get<std::string>("<xmlattr>.name", "robot");

    std::map<std::string, pinocchio::Inertia> links;
    std::map<std::string, std::vector<detail::UrdfJoint>> childrenByParent;
    std::set<std::string> childLinks;

    for (const auto& kv : robot)
    {
        if (kv.first == "link")
        {
            const std::string name = kv.second.get<std::string>("<xmlattr>.name");
            links[name] = detail::parseInertia(kv.second);
        }
        else if (kv.first == "joint")
        {
            detail::UrdfJoint j;
            j.name = kv.second.get<std::string>("<xmlattr>.name");
            j.type = kv.second.get<std::string>("<xmlattr>.type");
            j.parentLink = kv.second.get<std::string>("parent.<xmlattr>.link");
            j.childLink = kv.second.get<std::string>("child.<xmlattr>.link");
            j.origin = detail::parseOrigin(kv.second);
            if (const auto ax = kv.second.get_child_optional("axis"))
            {
                j.axis = detail::parseVec3(ax->get<std::string>("<xmlattr>.xyz", ""), Eigen::Vector3d::UnitX());
            }
            if (const auto lim = kv.second.get_child_optional("limit"))
            {
                j.lower = lim->get<double>("<xmlattr>.lower", j.lower);
                j.upper = lim->get<double>("<xmlattr>.upper", j.upper);
                j.effort = lim->get<double>("<xmlattr>.effort", j.effort);
                j.velocity = lim->get<double>("<xmlattr>.velocity", j.velocity);
            }
            if (const auto dyn = kv.second.get_child_optional("dynamics"))
            {
                j.damping = dyn->get<double>("<xmlattr>.damping", 0.0);
                j.friction = dyn->get<double>("<xmlattr>.friction", 0.0);
            }
            childrenByParent[j.parentLink].push_back(j);
            childLinks.insert(j.childLink);
        }
    }

    std::string rootLink;
    for (const auto& kv : links)
    {
        if (childLinks.find(kv.first) == childLinks.end())
        {
            rootLink = kv.first;
            break;
        }
    }
    if (rootLink.empty())
        throw std::runtime_error("URDF '" + filename + "' has no root link");

    model = pinocchio::Model();
    model.name = robotName;
    const pinocchio::Frame& rootFrame = model.frames[0];
    model.addFrame(pinocchio::Frame(rootLink, rootFrame.parentJoint, 0,
                                    rootFrame.placement, pinocchio::BODY, links[rootLink]));
    detail::parseTreeRecursive(rootLink, links, childrenByParent, model);
}

} // namespace zjt_urdf
