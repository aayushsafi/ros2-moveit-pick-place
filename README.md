# Pick and Place with MoveIt 2 (C++)

Work in progress: a simulated Franka Panda arm that picks up an object and places it elsewhere,
planning collision-free motions with **MoveIt 2** on **ROS 2 Jazzy**. All logic is written in C++.

## Status
- [x] Phase 3: first MoveIt node: named pose, joint goal, pose goal (IK), Cartesian path
- [x] Phase 4: planning scene: table, object and wall from code, planning around the wall
- [x] Phase 5: pick and place: grasp the box, carry it over the wall, put it down
- [ ] Phase 6: tests, CI, Docker, demo GIF

## Run
```bash
# terminal 1: Panda simulation with MoveIt and RViz
ros2 launch moveit_resources_panda_moveit_config demo.launch.py
# terminal 2
ros2 run moveit_pick_place move_arm_demo   # Phase 3
ros2 run moveit_pick_place scene_demo      # Phase 4
ros2 run moveit_pick_place pick_place      # Phase 5
```
