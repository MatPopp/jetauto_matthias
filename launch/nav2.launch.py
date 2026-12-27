"""Nav2 for "Move to pose" (feature_definitions/move_to_pose.md), with the parameters of this repository.

    ros2 launch ~/jetauto_matthias/launch/nav2.launch.py

It needs the robot stack and a running mapping (map -> odom, /map). Not nav2_bringup's launch file: that publishes on
/cmd_vel, which the chassis listens to. Here the speeds go to /nav/cmd_vel, and only navigation/nav_relay.py hands them on.
"""
from pathlib import Path

from launch import LaunchDescription
from launch_ros.actions import Node

FOLDER = Path(__file__).resolve().parent.parent / 'config' / 'nav2'
NODES = ['planner_server', 'controller_server', 'behavior_server', 'bt_navigator']


def generate_launch_description():
    params = [str(FOLDER / 'nav2.yaml')]
    tree = str(FOLDER / 'behavior.xml')
    speeds = [('cmd_vel', 'nav/cmd_vel')]

    def server(package, name, extra=()):
        return Node(package=package, executable=name, name=name, output='screen', parameters=params + list(extra),
                    remappings=speeds)

    return LaunchDescription([
        server('nav2_planner', 'planner_server'),
        server('nav2_controller', 'controller_server'),
        server('nav2_behaviors', 'behavior_server'),             # only "wait"
        server('nav2_bt_navigator', 'bt_navigator',
               [{'default_nav_to_pose_bt_xml': tree, 'default_nav_through_poses_bt_xml': tree}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_navigation',
             output='screen', parameters=[{'autostart': True, 'node_names': NODES}]),
    ])
