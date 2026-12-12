#!/usr/bin/env python3

import os

from ament_index_python.packages import (
    get_package_share_directory
)

from launch import LaunchDescription

from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction
)

from launch.launch_description_sources import (
    PythonLaunchDescriptionSource
)

from launch.conditions import IfCondition

from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node


def launch_setup(context):

    # ==============================================================
    # PACKAGE DIRECTORIES
    # ==============================================================

    stack_share = get_package_share_directory(
        'f1tenth_stack'
    )

    motor_arbiter_share = get_package_share_directory(
        'motor_arbiter'
    )

    brake_controller_share = get_package_share_directory(
        'brake_controller'
    )

    brake_request_arbiter_share = get_package_share_directory(
        'brake_request_arbiter'
    )

    joy_safety_share = get_package_share_directory(
        'joy_safety'
    )

    # ==============================================================
    # DRIVING MODE
    # ==============================================================

    driving_mode = LaunchConfiguration(
        'driving_mode'
    ).perform(context)

    if driving_mode not in ('manual', 'autonomous', 'switchable'):

        raise RuntimeError(
            'driving_mode must be manual, autonomous, or switchable'
        )

    manual_without_ttc = IfCondition(
        LaunchConfiguration('manual_without_ttc')
    ).evaluate(context)
    if driving_mode != 'manual' and manual_without_ttc:
        raise RuntimeError('manual_without_ttc is only valid in manual mode')
    require_ttc = not manual_without_ttc

    ttc_v3_simulation = IfCondition(
        LaunchConfiguration('ttc_v3_simulation')
    ).evaluate(context)
    if ttc_v3_simulation and (
        driving_mode != 'switchable'
        or any(IfCondition(LaunchConfiguration(name)).evaluate(context)
               for name in ('enable_hardware', 'enable_lidar', 'enable_joystick'))
    ):
        raise RuntimeError('TTC V3 simulation requires switchable mode and all physical drivers disabled')

    # ==============================================================
    # MUX CONFIGURATION
    # ==============================================================

    if driving_mode == 'manual':

        mux_file = 'mux.yaml'

    else:

        mux_file = 'mux_autonomous.yaml'

    mux_config = os.path.join(
        stack_share,
        'config',
        mux_file
    )

    # ==============================================================
    # JOYSTICK DRIVER
    # ==============================================================

    joy_node = Node(

        package='joy',

        executable='joy_node',

        name='joy',
        condition=IfCondition(LaunchConfiguration('enable_joystick')),

        output='screen',

        parameters=[
            LaunchConfiguration('joy_config')
        ]
    )

    # ==============================================================
    # JOYSTICK SAFETY
    # ==============================================================

    joy_safety_launch = IncludeLaunchDescription(

        PythonLaunchDescriptionSource(

            os.path.join(

                joy_safety_share,

                'launch',

                'joy_safety.launch.py'
            )
        )
    )

    # ==============================================================
    # BRAKE CONTROLLER
    # ==============================================================

    brake_controller_launch = IncludeLaunchDescription(

        PythonLaunchDescriptionSource(

            os.path.join(

                brake_controller_share,

                'launch',

                'brake_controller.launch.py'
            )
        )
    )

    # ==============================================================
    # BRAKE REQUEST ARBITER
    # ==============================================================

    brake_request_arbiter_node = Node(
        package='brake_request_arbiter',
        executable='brake_request_arbiter',
        name='brake_request_arbiter',
        output='screen',
        parameters=[
            os.path.join(
                brake_request_arbiter_share, 'config', 'brake_request_arbiter.yaml'
            ),
            {'require_ttc': require_ttc},
        ],
    )

    # ==============================================================
    # MOTOR ARBITER
    # ==============================================================

    motor_arbiter_launch = IncludeLaunchDescription(

        PythonLaunchDescriptionSource(

            os.path.join(

                motor_arbiter_share,

                'launch',

                'motor_arbiter.launch.py'
            )
        )
    )

    # ==============================================================
    # ACKERMANN MUX
    # ==============================================================

    ackermann_mux_node = Node(

        package='ackermann_mux',

        executable='ackermann_mux',

        name='ackermann_mux',

        output='screen',

        parameters=[
            mux_config
        ]
    )

    # ==============================================================
    # ACKERMANN TO VESC
    # ==============================================================
    #
    # IMPORTANT:
    #
    # The converter must NOT publish directly to the real
    # VESC motor speed command topic.
    #
    # All propulsion requests pass through motor_arbiter.
    #
    # Steering remains on the original path.
    #

    ackermann_to_vesc_node = Node(

        package='vesc_ackermann',

        executable='ackermann_to_vesc_node',

        name='ackermann_to_vesc_node',

        output='screen',

        parameters=[
            LaunchConfiguration('vesc_config')
        ],

        remappings=[

            (
                '/commands/motor/speed',

                '/commands/motor/speed_raw'
            ),

        ]
    )

    # ==============================================================
    # VESC DRIVER
    # ==============================================================
    #
    # Disabled by default for software-only integration testing.
    #

    vesc_driver_node = Node(

        package='vesc_driver',

        executable='vesc_driver_node',

        name='vesc_driver_node',

        output='screen',

        parameters=[
            LaunchConfiguration('vesc_config')
        ],

        condition=IfCondition(
            LaunchConfiguration('enable_hardware')
        )
    )

    # ==============================================================
    # VESC ODOMETRY
    # ==============================================================

    vesc_to_odom_node = Node(

        package='vesc_ackermann',

        executable='vesc_to_odom_node',

        name='vesc_to_odom_node',

        output='screen',

        parameters=[
            LaunchConfiguration('vesc_config')
        ],

        condition=IfCondition(
            LaunchConfiguration('enable_hardware')
        )
    )

    # ==============================================================
    # HOKUYO LIDAR
    # ==============================================================

    hokuyo_node = Node(

        package='urg_node',

        executable='urg_node_driver',

        name='hokuyo',

        output='screen',

        parameters=[
            LaunchConfiguration('sensors_config')
        ],

        remappings=[

            ('scan', '/scan'),

        ],

        condition=IfCondition(
            LaunchConfiguration('enable_lidar')
        )
    )

    # ==============================================================
    # STATIC TRANSFORM
    # ==============================================================

    static_tf_node = Node(

        package='tf2_ros',

        executable='static_transform_publisher',

        name='static_baselink_to_laser',

        arguments=[

            '0.27',

            '0.0',

            '0.11',

            '0.0',

            '0.0',

            '0.0',

            'base_link',

            'laser'
        ]
    )

    # ==============================================================
    # CORE NODES — BOTH DRIVING MODES
    # ==============================================================

    nodes = [

        joy_node,

        joy_safety_launch,

        brake_controller_launch,

        brake_request_arbiter_node,

        motor_arbiter_launch,


        ackermann_to_vesc_node,

        vesc_to_odom_node,

        vesc_driver_node,

        hokuyo_node,

        static_tf_node,

    ]

    if driving_mode == 'switchable':
        manager_share = get_package_share_directory('drive_mode_manager')
        nodes.remove(brake_controller_launch)
        nodes.remove(motor_arbiter_launch)
        nodes.extend([
            Node(
                package='drive_mode_manager',
                executable='drive_mode_manager',
                parameters=[
                    os.path.join(manager_share, 'config', 'drive_mode_manager.yaml'),
                    {'require_v3_envelope': ttc_v3_simulation},
                ],
                output='screen',
            ),
            Node(
                package='brake_controller',
                executable='brake_controller',
                parameters=[os.path.join(brake_controller_share, 'config', 'brake_controller.yaml')],
                remappings=[('/brake/requested_deceleration', '/brake/selected_requested_deceleration')],
                output='screen',
            ),
            Node(
                package='motor_arbiter',
                executable='motor_arbiter',
                parameters=[
                    os.path.join(motor_arbiter_share, 'config', 'motor_arbiter.yaml'),
                    {'require_mode_manager': True},
                ],
                output='screen',
            ),
        ])
    else:
        nodes.append(ackermann_mux_node)

    if require_ttc:
        ttc_share = get_package_share_directory('ttc_safety')
        if driving_mode == 'switchable':
            nodes.append(Node(
                package='ttc_safety',
                executable='ttc_safety',
                output='screen',
                parameters=[
                    os.path.join(ttc_share, 'config', 'ttc_safety.yaml'),
                    *([os.path.join(ttc_share, 'config', 'ttc_v3_simulation.yaml')]
                      if ttc_v3_simulation else []),
                    {'supervised_manual_reverse': True},
                ],
            ))
        else:
            nodes.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(ttc_share, 'launch', 'ttc_safety.launch.py')
                )
            ))

    # ==============================================================
    # MANUAL DRIVING ONLY
    # ==============================================================

    if driving_mode in ('manual', 'switchable'):
        throttle_overrides = (
            {'require_manual_enable': True}
            if driving_mode == 'switchable' else {}
        )
        nodes.append(Node(
            package='f1tenth_stack',
            executable='throttle_mix',
            name='throttle_mix',
            output='screen',
            parameters=[LaunchConfiguration('throttle_mix_config'), throttle_overrides],
        ))
    if driving_mode == 'manual':
        nodes.append(Node(
            package='joy_teleop',
            executable='joy_teleop',
            name='joy_teleop',
            output='screen',
            parameters=[LaunchConfiguration('joy_config')],
        ))

    # ==============================================================
    # AUTONOMOUS DRIVING
    # ==============================================================
    #
    # joy_safety remains active.
    #
    # Manual throttle_mix and joy_teleop are not launched.
    #
    # Autonomous racing nodes are launched separately.
    #

    return nodes


def generate_launch_description():

    stack_share = get_package_share_directory(
        'f1tenth_stack'
    )

    # ==============================================================
    # CONFIGURATION FILES
    # ==============================================================

    joy_config = os.path.join(

        stack_share,

        'config',

        'joy_teleop.yaml'
    )

    vesc_config = os.path.join(

        stack_share,

        'config',

        'vesc.yaml'
    )

    sensors_config = os.path.join(

        stack_share,

        'config',

        'sensors.yaml'
    )

    throttle_mix_config = os.path.join(

        stack_share,

        'config',

        'throttle_mix.yaml'
    )

    # ==============================================================
    # LAUNCH ARGUMENTS
    # ==============================================================

    return LaunchDescription([

        DeclareLaunchArgument(

            'driving_mode',

            default_value='manual',

            description=(
                'Select fixed manual, fixed autonomous, or controller-switchable driving'
            )
        ),

        DeclareLaunchArgument(
            'manual_without_ttc',
            default_value='false',
            description='Omit TTC only for explicit manual testing',
        ),

        DeclareLaunchArgument(
            'ttc_v3_simulation',
            default_value='false',
            description='Enable the uncalibrated V3 fixture only with all physical drivers disabled',
        ),

        DeclareLaunchArgument(
            'enable_joystick',
            default_value='true',
            description='Start the physical joystick driver',
        ),

        DeclareLaunchArgument(

            'enable_hardware',

            default_value='false',

            description=(
                'Enable the VESC driver and motor odometry'
            )
        ),

        DeclareLaunchArgument(

            'enable_lidar',

            default_value='true',

            description='Enable Hokuyo LiDAR'
        ),

        DeclareLaunchArgument(

            'joy_config',

            default_value=joy_config
        ),

        DeclareLaunchArgument(

            'vesc_config',

            default_value=vesc_config
        ),

        DeclareLaunchArgument(

            'sensors_config',

            default_value=sensors_config
        ),

        DeclareLaunchArgument(

            'throttle_mix_config',

            default_value=throttle_mix_config
        ),

        OpaqueFunction(
            function=launch_setup
        ),

    ])