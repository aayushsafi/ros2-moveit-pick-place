// Phase 3: first MoveIt 2 node.
// Moves the Panda arm through the four kinds of goals used later for pick and place:
//   1) a named pose from the robot's SRDF   2) a joint goal (7 joint angles)
//   3) a pose goal (MoveIt solves the IK)   4) Cartesian moves (straight lines)
// Run it while the Panda demo is running:
//   ros2 launch moveit_resources_panda_moveit_config demo.launch.py
//   ros2 run moveit_pick_place move_arm_demo
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <rclcpp/rclcpp.hpp>
#if __has_include(<moveit/move_group_interface/move_group_interface.hpp>)
#include <moveit/move_group_interface/move_group_interface.hpp>
#else
#include <moveit/move_group_interface/move_group_interface.h>
#endif

using moveit::planning_interface::MoveGroupInterface;

namespace {

// Plan to the target that is currently set on the arm, then execute the plan.
bool plan_and_execute(MoveGroupInterface& arm, const rclcpp::Logger& log, const std::string& step) {
    MoveGroupInterface::Plan plan;
    if (!static_cast<bool>(arm.plan(plan))) {
        RCLCPP_ERROR(log, "[%s] planning failed", step.c_str());
        return false;
    }
    RCLCPP_INFO(log, "[%s] plan found, executing ...", step.c_str());
    if (!static_cast<bool>(arm.execute(plan))) {
        RCLCPP_ERROR(log, "[%s] execution failed", step.c_str());
        return false;
    }
    RCLCPP_INFO(log, "[%s] done", step.c_str());
    return true;
}

// Move the hand in a straight line up or down by dz metres, keeping its orientation.
bool cartesian_move_z(MoveGroupInterface& arm, const rclcpp::Logger& log, double dz, const std::string& step) {
    geometry_msgs::msg::Pose target = arm.getCurrentPose().pose;
    target.position.z += dz;
    const std::vector<geometry_msgs::msg::Pose> waypoints = {target};

    moveit_msgs::msg::RobotTrajectory trajectory;
    const double eef_step = 0.01;  // interpolate every 1 cm
    const double fraction = arm.computeCartesianPath(waypoints, eef_step, trajectory);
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

bool run_demo(MoveGroupInterface& arm, const rclcpp::Logger& log) {
    // 1) Named pose: "ready" is stored in the Panda's SRDF
    arm.setNamedTarget("ready");
    if (!plan_and_execute(arm, log, "1 named pose 'ready'")) return false;

    // 2) Joint goal: set all 7 joint angles directly (radians).
    //    Same as "ready", but joint 1 (the base) turned by 0.8 rad.
    const std::vector<double> joints = {0.8, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785};
    arm.setJointValueTarget(joints);
    if (!plan_and_execute(arm, log, "2 joint goal")) return false;

    // 3) Pose goal: where the hand should be (x, y, z in metres, base frame) and how it
    //    is turned (quaternion). This orientation points the gripper straight down.
    geometry_msgs::msg::Pose target;
    target.position.x = 0.4;
    target.position.y = 0.2;
    target.position.z = 0.6;
    target.orientation.x = 0.9239;
    target.orientation.y = -0.3827;
    target.orientation.z = 0.0;
    target.orientation.w = 0.0;
    arm.setPoseTarget(target);
    if (!plan_and_execute(arm, log, "3 pose goal")) return false;

    // 4) Cartesian moves: straight down 15 cm, then straight back up, as two separate moves.
    //    (One path that goes down and back along the same line makes a 180-degree turnaround,
    //    which MoveIt's timing step cannot handle.) This is how the gripper approaches an object.
    if (!cartesian_move_z(arm, log, -0.15, "4a Cartesian down")) return false;
    if (!cartesian_move_z(arm, log, +0.15, "4b Cartesian up")) return false;

    // Back to the start
    arm.setNamedTarget("ready");
    return plan_and_execute(arm, log, "5 back to 'ready'");
}

}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>(
        "move_arm_demo",
        rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
    const auto log = node->get_logger();

    // MoveGroupInterface needs the node to spin in the background to receive the robot state.
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    std::thread spinner([&executor] { executor.spin(); });

    MoveGroupInterface arm(node, "panda_arm");
    arm.setMaxVelocityScalingFactor(0.5);
    arm.setMaxAccelerationScalingFactor(0.5);
    RCLCPP_INFO(log, "Planning frame: %s, end-effector link: %s",
                arm.getPlanningFrame().c_str(), arm.getEndEffectorLink().c_str());

    const bool ok = run_demo(arm, log);
    RCLCPP_INFO(log, ok ? "Demo finished successfully" : "Demo stopped with an error");

    rclcpp::shutdown();
    spinner.join();
    return ok ? 0 : 1;
}
