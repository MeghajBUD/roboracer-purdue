#!/usr/bin/env python3

import os

from launch import LaunchDescription
from launch_ros.actions import Node

from ament_index_python.packages import (
    get_package_share_directory
)


def generate_launch_description():

    package_share = get_package_share_directory(
        'brake_request_arbiter'
    )

    config_file = os.path.join(
        package_share,
        'config',
        'brake_request_arbiter.yaml'
    )

    return LaunchDescription([

        Node(
            package='brake_request_arbiter',
            executable='brake_request_arbiter',
            name='brake_request_arbiter',
            output='screen',
            parameters=[
                config_file
            ],
        ),

    ])