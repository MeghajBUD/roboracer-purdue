#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from std_msgs.msg import Float64


class BrakeRequestArbiter(Node):
    """
    Merge normal and safety braking requests into one final
    desired-deceleration request.

    INPUTS
    ======

    /speed/brake_request
        Normal braking requested by speed_controller.

    /safety/brake_request
        Emergency braking requested by TTC or another safety system.

    Both inputs represent:

        positive desired deceleration [m/s^2]

    They are NOT motor current.


    OUTPUT
    ======

    /brake/request

        Final desired deceleration delivered to brake_controller.


    ARBITRATION RULE
    ================

    The largest FRESH valid request wins.

    Example:

        speed request  = 1.5 m/s^2
        safety request = 0.0

        output = 1.5


        speed request  = 1.5
        safety request = 4.0

        output = 4.0


        speed request  = 5.0
        safety request = 3.0

        output = 5.0


    WHY MAX()?
    ==========

    Safety should never accidentally reduce braking that another
    controller is already requesting.

    Each input also has a watchdog.

    If a publisher stops sending commands, its old request expires.
    """

    def __init__(self):
        super().__init__('brake_request_arbiter')

        # ================================================================
        # PARAMETERS - TOPICS
        # ================================================================

        self.declare_parameter(
            'speed_brake_topic',
            '/speed/brake_request'
        )

        self.declare_parameter(
            'safety_brake_topic',
            '/safety/brake_request'
        )

        self.declare_parameter(
            'output_topic',
            '/brake/request'
        )

        # ================================================================
        # PARAMETERS - CONTROL
        # ================================================================

        self.declare_parameter(
            'control_rate',
            100.0
        )

        self.declare_parameter(
            'speed_request_timeout',
            0.20
        )

        self.declare_parameter(
            'safety_request_timeout',
            0.20
        )

        self.declare_parameter(
            'maximum_brake_request',
            5.0
        )

        self.declare_parameter(
            'zero_threshold',
            0.01
        )

        # ================================================================
        # LOAD PARAMETERS
        # ================================================================

        self.speed_brake_topic = (
            self.get_parameter('speed_brake_topic')
            .get_parameter_value()
            .string_value
        )

        self.safety_brake_topic = (
            self.get_parameter('safety_brake_topic')
            .get_parameter_value()
            .string_value
        )

        self.output_topic = (
            self.get_parameter('output_topic')
            .get_parameter_value()
            .string_value
        )

        self.control_rate = (
            self.get_parameter('control_rate')
            .get_parameter_value()
            .double_value
        )

        self.speed_request_timeout = (
            self.get_parameter('speed_request_timeout')
            .get_parameter_value()
            .double_value
        )

        self.safety_request_timeout = (
            self.get_parameter('safety_request_timeout')
            .get_parameter_value()
            .double_value
        )

        self.maximum_brake_request = (
            self.get_parameter('maximum_brake_request')
            .get_parameter_value()
            .double_value
        )

        self.zero_threshold = (
            self.get_parameter('zero_threshold')
            .get_parameter_value()
            .double_value
        )

        # ================================================================
        # INTERNAL STATE
        # ================================================================

        self.speed_request = 0.0
        self.safety_request = 0.0

        self.last_speed_request_time = None
        self.last_safety_request_time = None

        self.previous_winner = 'none'

        # ================================================================
        # SUBSCRIBERS
        # ================================================================

        self.speed_sub = self.create_subscription(
            Float64,
            self.speed_brake_topic,
            self.speed_request_callback,
            10
        )

        self.safety_sub = self.create_subscription(
            Float64,
            self.safety_brake_topic,
            self.safety_request_callback,
            10
        )

        # ================================================================
        # PUBLISHER
        # ================================================================

        self.output_pub = self.create_publisher(
            Float64,
            self.output_topic,
            10
        )

        # ================================================================
        # CONTROL LOOP
        # ================================================================

        period = 1.0 / self.control_rate

        self.timer = self.create_timer(
            period,
            self.control_loop
        )

        # ================================================================
        # STARTUP LOGGING
        # ================================================================

        self.get_logger().info(
            '==================================================='
        )

        self.get_logger().info(
            'Brake Request Arbiter started'
        )

        self.get_logger().info(
            f'Speed brake input: {self.speed_brake_topic}'
        )

        self.get_logger().info(
            f'Safety brake input: {self.safety_brake_topic}'
        )

        self.get_logger().info(
            f'Final brake output: {self.output_topic}'
        )

        self.get_logger().info(
            f'Max request: {self.maximum_brake_request:.2f} m/s^2'
        )

        self.get_logger().info(
            'Arbitration: largest fresh request wins'
        )

        self.get_logger().info(
            '==================================================='
        )

    # ====================================================================
    # INPUT CALLBACKS
    # ====================================================================

    def speed_request_callback(
        self,
        msg: Float64
    ):

        value = self.sanitize_request(
            msg.data
        )

        self.speed_request = value

        self.last_speed_request_time = (
            self.get_clock().now()
        )

    def safety_request_callback(
        self,
        msg: Float64
    ):

        value = self.sanitize_request(
            msg.data
        )

        self.safety_request = value

        self.last_safety_request_time = (
            self.get_clock().now()
        )

    # ====================================================================
    # SANITIZE INPUT
    # ====================================================================

    def sanitize_request(
        self,
        value: float
    ) -> float:

        # Negative braking makes no sense through this interface.
        value = max(
            0.0,
            value
        )

        # Clamp against global deceleration limit.
        value = min(
            value,
            self.maximum_brake_request
        )

        # Remove tiny floating-point values.
        if value < self.zero_threshold:
            value = 0.0

        return value

    # ====================================================================
    # WATCHDOG
    # ====================================================================

    def request_is_fresh(
        self,
        timestamp,
        timeout: float
    ) -> bool:

        if timestamp is None:
            return False

        now = self.get_clock().now()

        age = (
            now
            -
            timestamp
        ).nanoseconds / 1e9

        return age <= timeout

    # ====================================================================
    # CONTROL LOOP
    # ====================================================================

    def control_loop(
        self
    ):

        # ================================================================
        # SPEED REQUEST
        # ================================================================

        if self.request_is_fresh(
            self.last_speed_request_time,
            self.speed_request_timeout
        ):

            active_speed_request = (
                self.speed_request
            )

        else:

            active_speed_request = 0.0

        # ================================================================
        # SAFETY REQUEST
        # ================================================================

        if self.request_is_fresh(
            self.last_safety_request_time,
            self.safety_request_timeout
        ):

            active_safety_request = (
                self.safety_request
            )

        else:

            active_safety_request = 0.0

        # ================================================================
        # ARBITRATION
        # ================================================================

        final_request = max(
            active_speed_request,
            active_safety_request
        )

        # Determine source for diagnostic logging.
        if final_request <= self.zero_threshold:

            winner = 'none'

        elif (
            active_safety_request
            >
            active_speed_request
        ):

            winner = 'safety'

        elif (
            active_speed_request
            >
            active_safety_request
        ):

            winner = 'speed'

        else:

            # Equal non-zero requests.
            winner = 'equal'

        # Only log when ownership changes.
        if winner != self.previous_winner:

            if winner == 'safety':

                self.get_logger().warn(
                    f'SAFETY brake request owns output: '
                    f'{final_request:.2f} m/s^2'
                )

            elif winner == 'speed':

                self.get_logger().info(
                    f'Speed controller owns brake output: '
                    f'{final_request:.2f} m/s^2'
                )

            elif winner == 'equal':

                self.get_logger().info(
                    f'Equal brake requests: '
                    f'{final_request:.2f} m/s^2'
                )

            else:

                self.get_logger().info(
                    'No active braking request'
                )

            self.previous_winner = winner

        # ================================================================
        # OUTPUT
        # ================================================================

        output = Float64()

        output.data = final_request

        self.output_pub.publish(
            output
        )


def main(args=None):

    rclpy.init(args=args)

    node = BrakeRequestArbiter()

    try:

        rclpy.spin(
            node
        )

    except KeyboardInterrupt:

        pass

    finally:

        node.destroy_node()

        rclpy.shutdown()


if __name__ == '__main__':

    main()