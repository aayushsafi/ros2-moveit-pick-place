// Unit tests for the pure task logic (no robot or MoveIt needed).
#include <cmath>

#include <gtest/gtest.h>

#include "moveit_pick_place/task_geometry.hpp"

using namespace moveit_pick_place;

namespace {

bool has_error(const Config& c, const std::string& part) {
    for (const auto& e : validate_config(c)) {
        if (e.find(part) != std::string::npos) return true;
    }
    return false;
}

}  // namespace

TEST(PoseTest, GripperPointsStraightDown) {
    const auto p = pose_pointing_down(0.5, 0.1, 0.4);
    const auto& q = p.orientation;
    // Unit quaternion
    EXPECT_NEAR(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w, 1.0, 1e-3);
    // The hand's z axis (direction of the fingers) after the rotation must point down: (0, 0, -1)
    const double zx = 2.0 * (q.x * q.z + q.w * q.y);
    const double zy = 2.0 * (q.y * q.z - q.w * q.x);
    const double zz = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
    EXPECT_NEAR(zx, 0.0, 1e-3);
    EXPECT_NEAR(zy, 0.0, 1e-3);
    EXPECT_NEAR(zz, -1.0, 1e-3);
    EXPECT_DOUBLE_EQ(p.position.x, 0.5);
    EXPECT_DOUBLE_EQ(p.position.y, 0.1);
    EXPECT_DOUBLE_EQ(p.position.z, 0.4);
}

TEST(TaskPosesTest, ApproachIsStraightAboveTheGrasp) {
    const Config c;
    const auto t = compute_task_poses(c);
    EXPECT_DOUBLE_EQ(t.pre_grasp.position.x, t.grasp.position.x);
    EXPECT_DOUBLE_EQ(t.pre_grasp.position.y, t.grasp.position.y);
    EXPECT_NEAR(t.pre_grasp.position.z - t.grasp.position.z, c.approach_distance, 1e-9);
    EXPECT_NEAR(t.pre_place.position.z - t.place.position.z, c.approach_distance, 1e-9);
    EXPECT_DOUBLE_EQ(t.grasp.position.y, c.pick_y);
    EXPECT_DOUBLE_EQ(t.place.position.y, c.place_y);
}

TEST(TaskPosesTest, FingersHoldTheBoxAtGraspHeight) {
    const Config c;
    const double fingertips = c.grasp_z - kFingerReach;
    EXPECT_GT(fingertips, c.table_top + c.gap);  // above the table
    EXPECT_LT(fingertips, box_top_z(c));         // below the top of the box
}

TEST(ValidateTest, DefaultConfigIsValid) {
    const auto errors = validate_config(Config{});
    EXPECT_TRUE(errors.empty()) << (errors.empty() ? "" : errors.front());
}

TEST(ValidateTest, PickAndPlaceOnSameSideIsRejected) {
    Config c;
    c.place_y = -0.10;
    EXPECT_TRUE(has_error(c, "opposite sides"));
}

TEST(ValidateTest, BoxOffTheTableIsRejected) {
    Config c;
    c.place_y = 0.50;
    EXPECT_TRUE(has_error(c, "on the table"));
}

TEST(ValidateTest, BoxTooCloseToTheWallIsRejected) {
    Config c;
    c.pick_y = -0.02;
    EXPECT_TRUE(has_error(c, "too close to the wall"));
}

TEST(ValidateTest, GraspTooLowHitsTheTable) {
    Config c;
    c.grasp_z = 0.30;
    EXPECT_TRUE(has_error(c, "hit the table"));
}

TEST(ValidateTest, GraspTooHighMissesTheBox) {
    Config c;
    c.grasp_z = 0.50;
    EXPECT_TRUE(has_error(c, "not reach the box"));
}

TEST(ValidateTest, BadMotionSettingsAreRejected) {
    Config c;
    c.velocity_scaling = 1.5;
    c.planning_attempts = 0;
    c.approach_distance = 0.0;
    EXPECT_TRUE(has_error(c, "velocity_scaling"));
    EXPECT_TRUE(has_error(c, "planning_attempts"));
    EXPECT_TRUE(has_error(c, "approach_distance"));
}

TEST(ValidateTest, GripWiderThanTheBoxIsRejected) {
    Config c;
    c.grip_width = 0.03;
    EXPECT_TRUE(has_error(c, "would not hold it"));
}
