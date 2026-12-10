"""Pick and place with the Panda arm in one command.

ros2 launch moveit_pick_place pick_place.launch.py
    starts the Panda simulation (MoveIt + RViz) and, after a delay, the pick_place node.
ros2 launch moveit_pick_place pick_place.launch.py start_demo:=false
    only starts the pick_place node (when the simulation is already running).
ros2 launch moveit_pick_place pick_place.launch.py params_file:=/path/to/my.yaml
    uses your own positions.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    start_demo = LaunchConfiguration('start_demo')
    params_file = LaunchConfiguration('params_file')
    delay = LaunchConfiguration('delay')

    demo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('moveit_resources_panda_moveit_config'), 'launch', 'demo.launch.py'])),
        condition=IfCondition(start_demo))

    def pick_place_node():
        return Node(package='moveit_pick_place', executable='pick_place', name='pick_place',
                    output='screen', parameters=[params_file])

    return LaunchDescription([
        DeclareLaunchArgument('start_demo', default_value='true',
                              description='Also start the Panda simulation (MoveIt + RViz)'),
        DeclareLaunchArgument('params_file',
                              default_value=PathJoinSubstitution(
                                  [FindPackageShare('moveit_pick_place'), 'config', 'pick_place.yaml']),
                              description='YAML file with positions and sizes'),
        DeclareLaunchArgument('delay', default_value='25.0',
                              description='Seconds to wait for the simulation before starting the task'),
        demo,
        # With the simulation: wait until MoveIt and the controllers are up
        TimerAction(period=delay, actions=[pick_place_node()], condition=IfCondition(start_demo)),
        # Without it: start right away
        TimerAction(period=0.0, actions=[pick_place_node()], condition=UnlessCondition(start_demo)),
    ])
