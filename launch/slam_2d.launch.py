"""The 2D mapping of the panel: the vendor's slam_toolbox with the vendor's settings, but a scan is kept only after the
robot has moved. With the vendor's settings every scan is kept, also while the robot stands: the saved map grew by
some MB per minute until slam_toolbox was minutes behind the robot (feature_definitions/map_memory.md).

    ros2 launch launch/slam_2d.launch.py                  # builds the map
    ros2 launch launch/slam_2d.launch.py update:=false    # only finds the robot in a loaded map, which does not grow

The vendor's files are not changed.
"""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

VENDOR = Path.home() / 'ros2_ws/src/slam/config/slam.yaml'
CHANGED = {
    'minimum_travel_distance': 0.1,      # m (vendor: 0, every scan)
    'minimum_time_interval': 0.5,        # s (vendor: 0.1)
}
# without updates nothing is kept, so every scan is used: a standing robot is placed at once, and turning corrects it
ONLY_FIND = {'mode': 'localization', 'minimum_travel_distance': 0.0}


def launch_setup(context):
    update = LaunchConfiguration('update').perform(context).lower() == 'true'
    program = 'sync_slam_toolbox_node' if update else 'localization_slam_toolbox_node'
    return [Node(
        package='slam_toolbox', executable=program, name='slam_toolbox', output='screen',
        parameters=[str(VENDOR), {**CHANGED, **({'mode': 'mapping'} if update else ONLY_FIND)}],
        remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static'), ('/map', 'map'), ('/map_metadata', 'map_metadata')])]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('update', default_value='true'),
                              OpaqueFunction(function=launch_setup)])
