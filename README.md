# Pick and Place with MoveIt 2 (C++)

[![CI](https://github.com/aayushsafi/ros2-moveit-pick-place/actions/workflows/ci.yml/badge.svg)](https://github.com/aayushsafi/ros2-moveit-pick-place/actions/workflows/ci.yml)

![Pick and place demo](docs/pick_place.gif)

Work in progress: a simulated Franka Panda arm that picks up an object and places it elsewhere,
planning collision-free motions with **MoveIt 2** on **ROS 2 Jazzy**. All logic is written in C++.

## Status
- [x] Phase 3: first MoveIt node: named pose, joint goal, pose goal (IK), Cartesian path
- [x] Phase 4: planning scene: table, object and wall from code, planning around the wall
- [x] Phase 5: pick and place: grasp the box, carry it over the wall, put it down
- [x] Phase 5b: positions in a YAML file, launch file, retry on failed plans
- [x] Phase 6a: unit tests for the task geometry and parameter checks, GitHub Actions CI
- [ ] Phase 6b: demo GIF, architecture notes

## Run
```bash
# everything in one command: simulation (MoveIt + RViz) and the pick-and-place task
ros2 launch moveit_pick_place pick_place.launch.py

# simulation already running in another terminal
ros2 launch moveit_pick_place pick_place.launch.py start_demo:=false
```
Positions and sizes are in `moveit_pick_place/config/pick_place.yaml` (no recompiling needed).

Earlier steps: `ros2 run moveit_pick_place move_arm_demo` (Phase 3), `ros2 run moveit_pick_place scene_demo` (Phase 4).

## Tests
The task logic (key poses, parameter checks) lives in `task_geometry.hpp` without any MoveIt
dependency, so it is unit-tested with GoogleTest:
```bash
colcon test --packages-select moveit_pick_place && colcon test-result --verbose
```
Invalid parameters (for example a grasp height where the fingers would hit the table) are
rejected at start-up with a clear message.
