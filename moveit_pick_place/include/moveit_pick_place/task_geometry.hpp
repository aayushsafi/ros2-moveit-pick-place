// Pure task logic without ROS communication or MoveIt: the task configuration, the poses the
// hand moves through, and a check that a configuration makes physical sense.
// Kept separate so it can be unit-tested without a running robot.
#pragma once

#include <cmath>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>

namespace moveit_pick_place {

// All values in metres, in the planning frame "world" (robot base at 0, 0, 0).
// The defaults are the same as in config/pick_place.yaml.
struct Config {
    double table_x = 0.55;            // table centre (x)
    double table_top = 0.20;          // height of the table surface
    double box_size = 0.04;           // box footprint (square)
    double box_height = 0.10;
    double gap = 0.005;               // box stands this far above the table
    double wall_height = 0.25;
    double pick_y = -0.20;            // where the box starts
    double place_y = 0.20;            // where it is put down
    double grasp_z = 0.385;           // height of panda_link8 when grasping
    double approach_distance = 0.10;  // straight move down/up before and after grasping
    double grip_width = 0.02;         // finger position when closed (each finger, from the centre)
    double velocity_scaling = 0.5;    // 0..1 of the maximum joint speed
    int planning_attempts = 3;        // retries for a failed plan
};

// Fixed geometry of the scene and the Panda hand
constexpr double kTableWidth = 0.80;      // table size in y
constexpr double kWallThickness = 0.02;   // wall size in y (centred at y = 0)
constexpr double kFingerReach = 0.11;     // from panda_link8 down to the fingertips
constexpr double kMaxFingerOpening = 0.04;  // per finger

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

// Height of the box centre and of the box top
inline double box_center_z(const Config& c) { return c.table_top + c.gap + c.box_height / 2.0; }
inline double box_top_z(const Config& c) { return c.table_top + c.gap + c.box_height; }

// The four key poses of the task
struct TaskPoses {
    geometry_msgs::msg::Pose pre_grasp;  // above the box
    geometry_msgs::msg::Pose grasp;      // fingers around the box
    geometry_msgs::msg::Pose pre_place;  // above the place spot
    geometry_msgs::msg::Pose place;      // box just above the table
};

inline TaskPoses compute_task_poses(const Config& c) {
    TaskPoses t;
    t.grasp = pose_pointing_down(c.table_x, c.pick_y, c.grasp_z);
    t.pre_grasp = pose_pointing_down(c.table_x, c.pick_y, c.grasp_z + c.approach_distance);
    t.place = pose_pointing_down(c.table_x, c.place_y, c.grasp_z);
    t.pre_place = pose_pointing_down(c.table_x, c.place_y, c.grasp_z + c.approach_distance);
    return t;
}

// Returns a list of problems; empty means the configuration is usable.
inline std::vector<std::string> validate_config(const Config& c) {
    std::vector<std::string> errors;
    const double fingertips_at_grasp = c.grasp_z - kFingerReach;
    const double side_limit = kTableWidth / 2.0 - c.box_size / 2.0;    // box must stay on the table
    const double wall_clearance = kWallThickness / 2.0 + c.box_size;   // keep away from the wall

    if (c.velocity_scaling <= 0.0 || c.velocity_scaling > 1.0)
        errors.push_back("velocity_scaling must be in (0, 1]");
    if (c.planning_attempts < 1) errors.push_back("planning_attempts must be at least 1");
    if (c.approach_distance <= 0.0) errors.push_back("approach_distance must be positive");
    if (c.box_size <= 0.0 || c.box_height <= 0.0) errors.push_back("box size must be positive");
    if (c.gap < 0.0) errors.push_back("gap must not be negative");
    if (c.pick_y * c.place_y >= 0.0)
        errors.push_back("pick_y and place_y must be on opposite sides of the wall");
    if (std::abs(c.pick_y) > side_limit || std::abs(c.place_y) > side_limit)
        errors.push_back("pick_y and place_y must keep the box on the table");
    if (std::abs(c.pick_y) < wall_clearance || std::abs(c.place_y) < wall_clearance)
        errors.push_back("pick_y and place_y are too close to the wall");
    if (fingertips_at_grasp <= c.table_top + c.gap)
        errors.push_back("grasp_z too low: the fingers would hit the table");
    if (fingertips_at_grasp >= box_top_z(c))
        errors.push_back("grasp_z too high: the fingers would not reach the box");
    if (2.0 * c.grip_width > c.box_size)
        errors.push_back("grip_width wider than the box: the fingers would not hold it");
    if (c.box_size / 2.0 >= kMaxFingerOpening)
        errors.push_back("box too wide for the open gripper");
    return errors;
}

}  // namespace moveit_pick_place
