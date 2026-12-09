"""FAST-LIO2 (hku-mars/FAST_LIO ROS2 branch, Livox dependency patched out) on /points + /imu.

Publishes /Odometry (camera_init -> body), /cloud_registered, /cloud_registered_body, /path
and the TF camera_init -> body.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# works both from the source tree and from share/seungho/launch
DEFAULT_CONFIG = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'fast_lio.yaml')


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('config', default_value=DEFAULT_CONFIG),
        Node(
            package='fast_lio',
            executable='fastlio_mapping',
            parameters=[LaunchConfiguration('config'),
                        {'use_sim_time': LaunchConfiguration('use_sim_time')}],
            output='screen',
        ),
    ])
