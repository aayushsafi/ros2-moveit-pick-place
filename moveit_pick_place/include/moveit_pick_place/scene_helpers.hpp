// Helpers to build collision objects for MoveIt's planning scene.
#pragma once

#include <string>

#include <geometry_msgs/msg/pose.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit_msgs/msg/object_color.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>

namespace moveit_pick_place {

// A box-shaped collision object: size (sx, sy, sz) in metres, centre at (x, y, z).
inline moveit_msgs::msg::CollisionObject make_box(const std::string& id, const std::string& frame, double sx,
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

inline moveit_msgs::msg::ObjectColor make_color(const std::string& id, float r, float g, float b) {
    moveit_msgs::msg::ObjectColor c;
    c.id = id;
    c.color.r = r;
    c.color.g = g;
    c.color.b = b;
    c.color.a = 1.0f;
    return c;
}

}  // namespace moveit_pick_place
