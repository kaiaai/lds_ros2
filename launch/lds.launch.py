# Copyright 2026 KAIA.AI, MAKERSPET.COM
#
# Licensed under the Apache License, Version 2.0 (the "License").
"""Launch the lds_node with a per-LiDAR parameter file.

  ros2 launch lds_ros2 lds.launch.py params:=lds02rr.yaml
  ros2 launch lds_ros2 lds.launch.py params:=/abs/path/to/my.yaml

Override individual values on top of the file, e.g. a different port:
  ros2 launch lds_ros2 lds.launch.py params:=ld14p.yaml \\
      ros_args:="--ros-args -p port:=/dev/ttyUSB0"  (or edit the yaml)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('lds_ros2')
    params = LaunchConfiguration('params')

    # Accept a bare filename (resolved against the package's config/) or an
    # absolute path.
    params_path = PythonExpression([
        "'", params, "' if '", params, "'.startswith('/') else '",
        os.path.join(share, 'config'), "/' + '", params, "'"])

    return LaunchDescription([
        DeclareLaunchArgument(
            'params', default_value='ld14p.yaml',
            description='parameter file: a name in config/ or an absolute path'),
        Node(
            package='lds_ros2',
            executable='lds_node',
            name='lds_node',
            output='screen',
            parameters=[params_path],
        ),
    ])
