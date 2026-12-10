// Phase 5: pick and place.
// The Panda picks up the red box on the right side of the table, carries it over the wall
// and puts it down on the left side. All motions are planned collision-free by MoveIt.
// Run it while the Panda demo is running:
//   ros2 launch moveit_resources_panda_moveit_config demo.launch.py
//   ros2 run moveit_pick_place pick_place
#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#if __has_include(<moveit/planning_scene_interface/planning_scene_interface.hpp>)
#include <moveit/planning_scene_interface/planning_scene_interface.hpp>
#else
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#endif

#include "moveit_pick_place/motion_helpers.hpp"
#include "moveit_pick_place/scene_helpers.hpp"

using moveit::planning_interface::PlanningSceneInterface;
using moveit_pick_place::cartesian_move_z;
using moveit_pick_place::make_box;
using moveit_pick_place::make_color;
using moveit_pick_place::MoveGroupInterface;
using moveit_pick_place::plan_and_execute;
using moveit_pick_place::pose_pointing_down;

namespace {

// ---- Scene layout (metres, planning frame "world", robot base at 0,0,0) ----
constexpr double kTableX = 0.55;      // table centre
constexpr double kTableTop = 0.20;    // height of the table surface
constexpr double kBoxSize = 0.04;     // box is 4 x 4 cm ...
constexpr double kBoxHeight = 0.10;   // ... and 10 cm high
constexpr double kGap = 0.005;        // box stands 5 mm above the table so it never "touches"
constexpr double kPickY = -0.20;      // box starts on the right
constexpr double kPlaceY = 0.20;      // and is put down on the left, behind the wall

// ---- Grasp geometry (pose of panda_link8, the flange above the hand) ----
// The fingertips are about 0.11 m below panda_link8. With the flange at kGraspZ the fingers
// hold the upper part of the box; kApproach is how far the hand moves straight down to grasp.
constexpr double kGraspZ = 0.385;
constexpr double kApproach = 0.10;
constexpr double kGripWidth = 0.02;   // each finger 2 cm from the centre = 4 cm box

const std::vector<std::string> kTouchLinks = {"panda_hand", "panda_leftfinger", "panda_rightfinger"};

void pause(double seconds) {
    std::this_thread::sleep_for(std::chrono::duration<double>(seconds));
}

bool build_scene(MoveGroupInterface& arm, PlanningSceneInterface& scene, const rclcpp::Logger& log) {
    const std::string frame = arm.getPlanningFrame();
    const double box_z = kTableTop + kGap + kBoxHeight / 2.0;
    const std::vector<moveit_msgs::msg::CollisionObject> objects = {
        make_box("table", frame, 0.40, 0.80, kTableTop, kTableX, 0.0, kTableTop / 2.0),
        make_box("box", frame, kBoxSize, kBoxSize, kBoxHeight, kTableX, kPickY, box_z),
        make_box("wall", frame, 0.30, 0.02, 0.25, kTableX + 0.05, 0.0, kTableTop + 0.125),
    };
    const std::vector<moveit_msgs::msg::ObjectColor> colors = {
        make_color("table", 0.55f, 0.35f, 0.20f),
        make_color("box", 0.90f, 0.10f, 0.10f),
        make_color("wall", 0.60f, 0.60f, 0.60f),
    };
    if (!scene.applyCollisionObjects(objects, colors)) {
        RCLCPP_ERROR(log, "[scene] could not add the objects");
        return false;
    }
    RCLCPP_INFO(log, "[scene] table, box and wall added");
    return true;
}

bool set_gripper(MoveGroupInterface& hand, const rclcpp::Logger& log, double finger_pos, const std::string& step) {
    hand.setJointValueTarget("panda_finger_joint1", finger_pos);
    return plan_and_execute(hand, log, step);
}

bool pick(MoveGroupInterface& arm, MoveGroupInterface& hand, const rclcpp::Logger& log) {
    // Open the gripper and go to the pre-grasp pose above the box
    hand.setNamedTarget("open");
    if (!plan_and_execute(hand, log, "pick 1/5 open gripper")) return false;
    arm.setPoseTarget(pose_pointing_down(kTableX, kPickY, kGraspZ + kApproach));
    if (!plan_and_execute(arm, log, "pick 2/5 above the box")) return false;

    // Straight down around the box
    if (!cartesian_move_z(arm, log, -kApproach, "pick 3/5 approach")) return false;

    // Attach the box to the hand first, so MoveIt allows the fingers to touch it, then close.
    // (There is no physics here: attaching is what makes the box move with the hand.)
    arm.attachObject("box", "panda_hand", kTouchLinks);
    pause(1.0);
    if (!set_gripper(hand, log, kGripWidth, "pick 4/5 close gripper")) return false;

    // Straight up with the box
    return cartesian_move_z(arm, log, +kApproach, "pick 5/5 lift");
}

bool place(MoveGroupInterface& arm, MoveGroupInterface& hand, const rclcpp::Logger& log) {
    // Carry the box to above the place spot. The wall is in the way, MoveIt plans over it.
    arm.setPoseTarget(pose_pointing_down(kTableX, kPlaceY, kGraspZ + kApproach));
    if (!plan_and_execute(arm, log, "place 1/4 carry over the wall")) return false;

    // Straight down until the box is just above the table
    if (!cartesian_move_z(arm, log, -kApproach, "place 2/4 lower")) return false;

    // Open first (fingers leave the box), then detach: the box stays on the table
    hand.setNamedTarget("open");
    if (!plan_and_execute(hand, log, "place 3/4 open gripper")) return false;
    arm.detachObject("box");
    pause(1.0);

    // Straight up, away from the box
    return cartesian_move_z(arm, log, +kApproach, "place 4/4 retreat");
}

bool run(MoveGroupInterface& arm, MoveGroupInterface& hand, PlanningSceneInterface& scene,
         const rclcpp::Logger& log) {
    // Clean up after an earlier run: release the box if still held, remove old objects
    arm.detachObject("box");
    scene.removeCollisionObjects({"table", "box", "wall"});
    pause(1.0);

    arm.setNamedTarget("ready");
    if (!plan_and_execute(arm, log, "start: ready")) return false;
    if (!build_scene(arm, scene, log)) return false;
    pause(1.0);

    if (!pick(arm, hand, log)) return false;
    RCLCPP_INFO(log, ">>> box picked up");
    if (!place(arm, hand, log)) return false;
    RCLCPP_INFO(log, ">>> box placed on the other side of the wall");

    arm.setNamedTarget("ready");
    return plan_and_execute(arm, log, "end: back to ready");
}

}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>(
        "pick_place", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
    const auto log = node->get_logger();

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    std::thread spinner([&executor] { executor.spin(); });

    MoveGroupInterface arm(node, "panda_arm");
    arm.setMaxVelocityScalingFactor(0.5);
    arm.setMaxAccelerationScalingFactor(0.5);
    arm.setPlanningTime(5.0);
    MoveGroupInterface hand(node, "hand");
    PlanningSceneInterface scene;

    const bool ok = run(arm, hand, scene, log);
    RCLCPP_INFO(log, ok ? "Pick and place finished successfully" : "Pick and place stopped with an error");

    rclcpp::shutdown();
    spinner.join();
    return ok ? 0 : 1;
}
