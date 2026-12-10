// Small helpers shared by the nodes: plan + execute, and straight up/down moves.
#pragma once

#include <string>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <rclcpp/rclcpp.hpp>
#if __has_include(<moveit/move_group_interface/move_group_interface.hpp>)
#include <moveit/move_group_interface/move_group_interface.hpp>
#else
#include <moveit/move_group_interface/move_group_interface.h>
#endif

namespace moveit_pick_place {

using moveit::planning_interface::MoveGroupInterface;

// Plan to the target that is currently set on the group, then execute the plan.
// Sampling-based planners are random, so a failed plan is retried up to `attempts` times.
inline bool plan_and_execute(MoveGroupInterface& group, const rclcpp::Logger& log, const std::string& step,
                             int attempts = 1) {
    MoveGroupInterface::Plan plan;
    bool planned = false;
    for (int i = 1; i <= attempts && !planned; ++i) {
        planned = static_cast<bool>(group.plan(plan));
        if (!planned && i < attempts) {
            RCLCPP_WARN(log, "[%s] planning attempt %d of %d failed, trying again", step.c_str(), i, attempts);
        }
    }
    if (!planned) {
        RCLCPP_ERROR(log, "[%s] planning failed", step.c_str());
        return false;
    }
    RCLCPP_INFO(log, "[%s] plan found (%zu points), executing ...", step.c_str(),
                plan.trajectory.joint_trajectory.points.size());
    if (!static_cast<bool>(group.execute(plan))) {
        RCLCPP_ERROR(log, "[%s] execution failed", step.c_str());
        return false;
    }
    RCLCPP_INFO(log, "[%s] done", step.c_str());
    return true;
}

// Move the hand in a straight line up or down by dz metres, keeping its orientation.
inline bool cartesian_move_z(MoveGroupInterface& arm, const rclcpp::Logger& log, double dz,
                             const std::string& step) {
    geometry_msgs::msg::Pose target = arm.getCurrentPose().pose;
    target.position.z += dz;
    const std::vector<geometry_msgs::msg::Pose> waypoints = {target};

    moveit_msgs::msg::RobotTrajectory trajectory;
    const double fraction = arm.computeCartesianPath(waypoints, 0.01, trajectory);
    RCLCPP_INFO(log, "[%s] %.0f %% of the path is possible", step.c_str(), fraction * 100.0);
    if (fraction < 0.99) {
        RCLCPP_ERROR(log, "[%s] incomplete, not executing", step.c_str());
        return false;
    }
    if (!static_cast<bool>(arm.execute(trajectory))) {
        RCLCPP_ERROR(log, "[%s] execution failed", step.c_str());
        return false;
    }
    RCLCPP_INFO(log, "[%s] done", step.c_str());
    return true;
}

// Pose of the hand (panda_link8) at x, y, z with the gripper pointing straight down.
inline geometry_msgs::msg::Pose pose_pointing_down(double x, double y, double z) {
    geometry_msgs::msg::Pose p;
    p.position.x = x;
    p.position.y = y;
    p.position.z = z;
    p.orientation.x = 0.9239;
    p.orientation.y = -0.3827;
    p.orientation.z = 0.0;
    p.orientation.w = 0.0;
    return p;
}

}  // namespace moveit_pick_place
