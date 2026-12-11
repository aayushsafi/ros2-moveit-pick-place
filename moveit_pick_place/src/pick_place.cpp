// Phase 5: pick and place.
// The Panda picks up the red box on one side of the table, carries it over the wall and puts it
// down on the other side. All motions are planned collision-free by MoveIt.
// Positions and sizes are ROS parameters (config/pick_place.yaml), so they can be changed
// without recompiling. Start everything with:
//   ros2 launch moveit_pick_place pick_place.launch.py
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
using moveit_pick_place::box_center_z;
using moveit_pick_place::cartesian_move_z;
using moveit_pick_place::compute_task_poses;
using moveit_pick_place::Config;
using moveit_pick_place::make_box;
using moveit_pick_place::make_color;
using moveit_pick_place::MoveGroupInterface;
using moveit_pick_place::plan_and_execute;
using moveit_pick_place::TaskPoses;
using moveit_pick_place::validate_config;

namespace {

double get_double(rclcpp::Node& node, const std::string& name, double default_value) {
    if (!node.has_parameter(name)) node.declare_parameter(name, default_value);
    return node.get_parameter(name).as_double();
}

int get_int(rclcpp::Node& node, const std::string& name, int default_value) {
    if (!node.has_parameter(name)) node.declare_parameter(name, default_value);
    return static_cast<int>(node.get_parameter(name).as_int());
}

// Read the parameters; the defaults come from the Config struct (task_geometry.hpp)
Config load_config(rclcpp::Node& node) {
    const Config d;
    Config c;
    c.table_x = get_double(node, "table_x", d.table_x);
    c.table_top = get_double(node, "table_top", d.table_top);
    c.box_size = get_double(node, "box_size", d.box_size);
    c.box_height = get_double(node, "box_height", d.box_height);
    c.gap = get_double(node, "gap", d.gap);
    c.wall_height = get_double(node, "wall_height", d.wall_height);
    c.pick_y = get_double(node, "pick_y", d.pick_y);
    c.place_y = get_double(node, "place_y", d.place_y);
    c.grasp_z = get_double(node, "grasp_z", d.grasp_z);
    c.approach_distance = get_double(node, "approach_distance", d.approach_distance);
    c.grip_width = get_double(node, "grip_width", d.grip_width);
    c.velocity_scaling = get_double(node, "velocity_scaling", d.velocity_scaling);
    c.planning_attempts = get_int(node, "planning_attempts", d.planning_attempts);
    return c;
}

const std::vector<std::string> kTouchLinks = {"panda_hand", "panda_leftfinger", "panda_rightfinger"};

void pause(double seconds) {
    std::this_thread::sleep_for(std::chrono::duration<double>(seconds));
}

class PickPlace {
public:
    PickPlace(MoveGroupInterface& arm, MoveGroupInterface& hand, PlanningSceneInterface& scene,
              const Config& cfg, const rclcpp::Logger& log)
        : arm_(arm), hand_(hand), scene_(scene), cfg_(cfg), poses_(compute_task_poses(cfg)), log_(log) {}

    bool run() {
        // Clean up after an earlier run: release the box if still held, remove old objects
        arm_.detachObject("box");
        scene_.removeCollisionObjects({"table", "box", "wall"});
        pause(1.0);

        arm_.setNamedTarget("ready");
        if (!move(arm_, "start: ready")) return false;
        if (!build_scene()) return false;
        pause(1.0);

        if (!pick()) return false;
        RCLCPP_INFO(log_, ">>> box picked up");
        if (!place()) return false;
        RCLCPP_INFO(log_, ">>> box placed at y = %.2f m", cfg_.place_y);

        arm_.setNamedTarget("ready");
        return move(arm_, "end: back to ready");
    }

private:
    bool move(MoveGroupInterface& group, const std::string& step) {
        return plan_and_execute(group, log_, step, cfg_.planning_attempts);
    }

    bool build_scene() {
        const std::string frame = arm_.getPlanningFrame();
        const double box_z = box_center_z(cfg_);
        const std::vector<moveit_msgs::msg::CollisionObject> objects = {
            make_box("table", frame, 0.40, 0.80, cfg_.table_top, cfg_.table_x, 0.0, cfg_.table_top / 2.0),
            make_box("box", frame, cfg_.box_size, cfg_.box_size, cfg_.box_height, cfg_.table_x, cfg_.pick_y, box_z),
            make_box("wall", frame, 0.30, 0.02, cfg_.wall_height, cfg_.table_x + 0.05, 0.0,
                     cfg_.table_top + cfg_.wall_height / 2.0),
        };
        const std::vector<moveit_msgs::msg::ObjectColor> colors = {
            make_color("table", 0.55f, 0.35f, 0.20f),
            make_color("box", 0.90f, 0.10f, 0.10f),
            make_color("wall", 0.60f, 0.60f, 0.60f),
        };
        if (!scene_.applyCollisionObjects(objects, colors)) {
            RCLCPP_ERROR(log_, "[scene] could not add the objects");
            return false;
        }
        RCLCPP_INFO(log_, "[scene] table, box (y = %.2f) and wall (%.2f m high) added", cfg_.pick_y,
                    cfg_.wall_height);
        return true;
    }

    bool set_fingers(double position, const std::string& step) {
        hand_.setJointValueTarget("panda_finger_joint1", position);
        return move(hand_, step);
    }

    bool pick() {
        hand_.setNamedTarget("open");
        if (!move(hand_, "pick 1/5 open gripper")) return false;
        arm_.setPoseTarget(poses_.pre_grasp);
        if (!move(arm_, "pick 2/5 above the box")) return false;
        if (!cartesian_move_z(arm_, log_, -cfg_.approach_distance, "pick 3/5 approach")) return false;

        // Attach first, so MoveIt allows the fingers to touch the box, then close.
        // (No physics here: attaching is what makes the box move with the hand.)
        arm_.attachObject("box", "panda_hand", kTouchLinks);
        pause(1.0);
        if (!set_fingers(cfg_.grip_width, "pick 4/5 close gripper")) return false;
        return cartesian_move_z(arm_, log_, +cfg_.approach_distance, "pick 5/5 lift");
    }

    bool place() {
        arm_.setPoseTarget(poses_.pre_place);
        if (!move(arm_, "place 1/4 carry over the wall")) return false;
        if (!cartesian_move_z(arm_, log_, -cfg_.approach_distance, "place 2/4 lower")) return false;

        // Open first (fingers leave the box), then detach: the box stays on the table
        hand_.setNamedTarget("open");
        if (!move(hand_, "place 3/4 open gripper")) return false;
        arm_.detachObject("box");
        pause(1.0);
        return cartesian_move_z(arm_, log_, +cfg_.approach_distance, "place 4/4 retreat");
    }

    MoveGroupInterface& arm_;
    MoveGroupInterface& hand_;
    PlanningSceneInterface& scene_;
    Config cfg_;
    TaskPoses poses_;
    rclcpp::Logger log_;
};

}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>(
        "pick_place", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
    const auto log = node->get_logger();
    const Config cfg = load_config(*node);
    RCLCPP_INFO(log, "Config: pick_y %.2f, place_y %.2f, grasp_z %.3f, approach %.2f, speed %.0f %%, %d attempts",
                cfg.pick_y, cfg.place_y, cfg.grasp_z, cfg.approach_distance, cfg.velocity_scaling * 100.0,
                cfg.planning_attempts);

    // Stop early with a clear message if the parameters make no physical sense
    const auto problems = validate_config(cfg);
    if (!problems.empty()) {
        for (const auto& p : problems) RCLCPP_ERROR(log, "Invalid parameters: %s", p.c_str());
        rclcpp::shutdown();
        return 1;
    }

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    std::thread spinner([&executor] { executor.spin(); });

    MoveGroupInterface arm(node, "panda_arm");
    arm.setMaxVelocityScalingFactor(cfg.velocity_scaling);
    arm.setMaxAccelerationScalingFactor(cfg.velocity_scaling);
    arm.setPlanningTime(5.0);
    MoveGroupInterface hand(node, "hand");
    PlanningSceneInterface scene;

    PickPlace task(arm, hand, scene, cfg, log);
    const bool ok = task.run();
    RCLCPP_INFO(log, ok ? "Pick and place finished successfully" : "Pick and place stopped with an error");

    rclcpp::shutdown();
    spinner.join();
    return ok ? 0 : 1;
}
