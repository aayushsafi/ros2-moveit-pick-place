// Phase 4: the planning scene from code.
// Adds a table, the box to pick and a wall to MoveIt's planning scene, then moves the hand
// from above the box to the other side of the wall. MoveIt must plan over or around the wall.
// Run it while the Panda demo is running:
//   ros2 launch moveit_resources_panda_moveit_config demo.launch.py
//   ros2 run moveit_pick_place scene_demo
#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit_msgs/msg/object_color.hpp>
#include <rclcpp/rclcpp.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#if __has_include(<moveit/planning_scene_interface/planning_scene_interface.hpp>)
#include <moveit/planning_scene_interface/planning_scene_interface.hpp>
#else
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#endif

#include "moveit_pick_place/motion_helpers.hpp"

using moveit::planning_interface::PlanningSceneInterface;
using moveit_pick_place::MoveGroupInterface;

namespace {

// A box-shaped collision object: size (sx, sy, sz) in metres, centre at (x, y, z).
moveit_msgs::msg::CollisionObject make_box(const std::string& id, const std::string& frame, double sx,
                                           double sy, double sz, double x, double y, double z) {
    moveit_msgs::msg::CollisionObject obj;
    obj.id = id;
    obj.header.frame_id = frame;

    shape_msgs::msg::SolidPrimitive box;
    box.type = shape_msgs::msg::SolidPrimitive::BOX;
    box.dimensions = {sx, sy, sz};

    geometry_msgs::msg::Pose pose;
    pose.position.x = x;
    pose.position.y = y;
    pose.position.z = z;
    pose.orientation.w = 1.0;

    obj.primitives.push_back(box);
    obj.primitive_poses.push_back(pose);
    obj.operation = moveit_msgs::msg::CollisionObject::ADD;  // ADD with an existing id replaces it
    return obj;
}

moveit_msgs::msg::ObjectColor make_color(const std::string& id, float r, float g, float b) {
    moveit_msgs::msg::ObjectColor c;
    c.id = id;
    c.color.r = r;
    c.color.g = g;
    c.color.b = b;
    c.color.a = 1.0f;
    return c;
}

bool run_demo(MoveGroupInterface& arm, PlanningSceneInterface& scene, const rclcpp::Logger& log) {
    using moveit_pick_place::plan_and_execute;
    using moveit_pick_place::pose_pointing_down;

    // 0) Remove objects left over from an earlier run, so the start pose is not in collision
    scene.removeCollisionObjects({"table", "box", "wall"});
    std::this_thread::sleep_for(std::chrono::seconds(1));

    // 1) Start from the "ready" pose
    arm.setNamedTarget("ready");
    if (!plan_and_execute(arm, log, "1 ready")) return false;

    // 2) Build the scene. All positions are in the planning frame ("world", robot base at 0,0,0).
    //    Table: 0.4 x 0.8 m (x from 0.35 to 0.75 m), top surface at z = 0.20 m.
    //    Box to pick: 4 x 4 x 10 cm, standing on the table on the right (y = -0.2).
    //    Wall: 25 cm high, x from 0.45 to 0.75 m, between the pick side (y < 0) and place side (y > 0).
    //    Everything stays at least 14 cm in front of the hand in the "ready" pose (hand at x ~ 0.31 m),
    //    otherwise the robot would start inside an object and MoveIt refuses to plan.
    const std::string frame = arm.getPlanningFrame();
    const std::vector<moveit_msgs::msg::CollisionObject> objects = {
        make_box("table", frame, 0.40, 0.80, 0.20, 0.55, 0.0, 0.10),
        make_box("box", frame, 0.04, 0.04, 0.10, 0.55, -0.20, 0.25),
        make_box("wall", frame, 0.30, 0.02, 0.25, 0.60, 0.0, 0.325),
    };
    const std::vector<moveit_msgs::msg::ObjectColor> colors = {
        make_color("table", 0.55f, 0.35f, 0.20f),  // brown
        make_color("box", 0.90f, 0.10f, 0.10f),    // red
        make_color("wall", 0.60f, 0.60f, 0.60f),   // grey
    };
    if (!scene.applyCollisionObjects(objects, colors)) {
        RCLCPP_ERROR(log, "[2 scene] could not add the objects");
        return false;
    }
    RCLCPP_INFO(log, "[2 scene] added %zu objects: table, box, wall", objects.size());
    std::this_thread::sleep_for(std::chrono::seconds(2));  // time to look at the scene in RViz

    // 3) Move the hand above the box (pick side). The hand (panda_link8) stays 0.25 m above the
    //    table top, so the fingers stay clear of the box.
    arm.setPoseTarget(pose_pointing_down(0.55, -0.20, 0.45));
    if (!plan_and_execute(arm, log, "3 above the box")) return false;

    // 4) Move to the place side. The straight way is blocked by the wall (top at z = 0.45 m),
    //    so the planner has to find a path over or around it.
    arm.setPoseTarget(pose_pointing_down(0.55, 0.20, 0.45));
    if (!plan_and_execute(arm, log, "4 over the wall to the place side")) return false;

    // 5) Back to "ready". The objects stay in the scene so you can look at them.
    arm.setNamedTarget("ready");
    return plan_and_execute(arm, log, "5 back to ready");
}

}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>(
        "scene_demo", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
    const auto log = node->get_logger();

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    std::thread spinner([&executor] { executor.spin(); });

    MoveGroupInterface arm(node, "panda_arm");
    arm.setMaxVelocityScalingFactor(0.5);
    arm.setMaxAccelerationScalingFactor(0.5);
    arm.setPlanningTime(5.0);
    PlanningSceneInterface scene;

    const bool ok = run_demo(arm, scene, log);
    RCLCPP_INFO(log, ok ? "Scene demo finished successfully" : "Scene demo stopped with an error");

    rclcpp::shutdown();
    spinner.join();
    return ok ? 0 : 1;
}
