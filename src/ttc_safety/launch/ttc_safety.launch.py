#!/usr/bin/env python3

import os

from launch import LaunchDescription

from launch_ros.actions import Node

from ament_index_python.packages import (
    get_package_share_directory
)


def generate_launch_description():

    package_share = get_package_share_directory(
        'ttc_safety'
    )

    config_file = os.path.join(
        package_share,
        'config',
        'ttc_safety.yaml'
    )

    return LaunchDescription([

        Node(
            package='ttc_safety',
            executable='ttc_safety',
            name='ttc_safety',
            output='screen',
            parameters=[
                config_file
            ],
        ),

    ])