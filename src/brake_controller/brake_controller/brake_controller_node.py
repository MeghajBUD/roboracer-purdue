#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node

from std_msgs.msg import Float64
from nav_msgs.msg import Odometry


class BrakeController(Node):
    """
    Reusable F1TENTH brake controller.

    INPUT
    -----
    /brake/request

        std_msgs/Float64

        Positive value representing desired vehicle deceleration
        magnitude in meters per second squared.

        Examples:

            0.0 -> no braking requested
            1.0 -> request approximately 1 m/s^2 deceleration
            2.0 -> request approximately 2 m/s^2 deceleration
            4.0 -> request approximately 4 m/s^2 deceleration


    OUTPUT
    ------
    /brake_controller/output

        std_msgs/Float64

        Positive VESC motor brake current in amps.


    DESIGN
    ------

    Phase 1:
        requested deceleration
            x amps_per_mps2
            = feedforward brake current

    Optional closed-loop correction:

        requested deceleration
                -
        measured deceleration
                |
                v
            PI correction
                |
                +
        feedforward current
                |
                v
        final brake current


    The motor arbiter remains responsible for ensuring that brake-current
    packets and motor-speed packets are not sent to the VESC simultaneously.
    """

    def __init__(self):
        super().__init__('brake_controller')

        # ================================================================
        # PARAMETERS
        # ================================================================

        self.declare_parameter(
            'brake_request_topic',
            '/brake/request'
        )

        self.declare_parameter(
            'brake_output_topic',
            '/brake_controller/output'
        )

        self.declare_parameter(
            'odom_topic',
            '/odom'
        )

        self.declare_parameter(
            'control_rate',
            100.0
        )

        # Feedforward conversion:
        #
        # motor brake amps
        # ----------------
        # requested m/s^2
        #
        self.declare_parameter(
            'amps_per_mps2',
            8.0
        )

        self.declare_parameter(
            'minimum_brake_current',
            0.0
        )

        # We intentionally start at your already-tested 30 A level.
        #
        # The motor arbiter still has its independent absolute 60 A clamp.
        self.declare_parameter(
            'maximum_brake_current',
            30.0
        )

        self.declare_parameter(
            'maximum_deceleration_request',
            5.0
        )

        self.declare_parameter(
            'request_timeout',
            0.20
        )

        self.declare_parameter(
            'enable_closed_loop',
            False
        )

        self.declare_parameter(
            'kp',
            2.0
        )

        self.declare_parameter(
            'ki',
            0.0
        )

        self.declare_parameter(
            'integral_limit',
            5.0
        )

        self.declare_parameter(
            'deceleration_filter_alpha',
            0.20
        )

        self.declare_parameter(
            'minimum_speed_for_feedback',
            0.10
        )

        # ================================================================
        # LOAD PARAMETERS
        # ================================================================

        self.brake_request_topic = (
            self.get_parameter('brake_request_topic')
            .get_parameter_value()
            .string_value
        )

        self.brake_output_topic = (
            self.get_parameter('brake_output_topic')
            .get_parameter_value()
            .string_value
        )

        self.odom_topic = (
            self.get_parameter('odom_topic')
            .get_parameter_value()
            .string_value
        )

        self.control_rate = (
            self.get_parameter('control_rate')
            .get_parameter_value()
            .double_value
        )

        self.amps_per_mps2 = (
            self.get_parameter('amps_per_mps2')
            .get_parameter_value()
            .double_value
        )

        self.minimum_brake_current = (
            self.get_parameter('minimum_brake_current')
            .get_parameter_value()
            .double_value
        )

        self.maximum_brake_current = (
            self.get_parameter('maximum_brake_current')
            .get_parameter_value()
            .double_value
        )

        self.maximum_deceleration_request = (
            self.get_parameter('maximum_deceleration_request')
            .get_parameter_value()
            .double_value
        )

        self.request_timeout = (
            self.get_parameter('request_timeout')
            .get_parameter_value()
            .double_value
        )

        self.enable_closed_loop = (
            self.get_parameter('enable_closed_loop')
            .get_parameter_value()
            .bool_value
        )

        self.kp = (
            self.get_parameter('kp')
            .get_parameter_value()
            .double_value
        )

        self.ki = (
            self.get_parameter('ki')
            .get_parameter_value()
            .double_value
        )

        self.integral_limit = (
            self.get_parameter('integral_limit')
            .get_parameter_value()
            .double_value
        )

        self.deceleration_filter_alpha = (
            self.get_parameter('deceleration_filter_alpha')
            .get_parameter_value()
            .double_value
        )

        self.minimum_speed_for_feedback = (
            self.get_parameter('minimum_speed_for_feedback')
            .get_parameter_value()
            .double_value
        )

        # ================================================================
        # INTERNAL STATE
        # ================================================================

        self.requested_deceleration = 0.0

        self.last_request_time = None

        self.current_speed = 0.0

        self.previous_speed = None

        self.previous_odom_time = None

        self.filtered_deceleration = 0.0

        self.integral_error = 0.0

        self.last_control_time = self.get_clock().now()

        # ================================================================
        # SUBSCRIBERS
        # ================================================================

        self.brake_request_sub = self.create_subscription(
            Float64,
            self.brake_request_topic,
            self.brake_request_callback,
            10
        )

        self.odom_sub = self.create_subscription(
            Odometry,
            self.odom_topic,
            self.odom_callback,
            20
        )

        # ================================================================
        # PUBLISHER
        # ================================================================

        self.brake_output_pub = self.create_publisher(
            Float64,
            self.brake_output_topic,
            10
        )

        # ================================================================
        # CONTROL LOOP
        # ================================================================

        period = 1.0 / self.control_rate

        self.control_timer = self.create_timer(
            period,
            self.control_loop
        )

        # ================================================================
        # STARTUP INFORMATION
        # ================================================================

        self.get_logger().info(
            '==================================================='
        )

        self.get_logger().info(
            'Brake Controller started'
        )

        self.get_logger().info(
            f'Brake request: {self.brake_request_topic}'
        )

        self.get_logger().info(
            f'Brake output: {self.brake_output_topic}'
        )

        self.get_logger().info(
            f'Odometry: {self.odom_topic}'
        )

        self.get_logger().info(
            f'Feedforward: {self.amps_per_mps2:.2f} A per m/s^2'
        )

        self.get_logger().info(
            f'Maximum output: {self.maximum_brake_current:.1f} A'
        )

        self.get_logger().info(
            f'Closed loop: {self.enable_closed_loop}'
        )

        self.get_logger().info(
            '==================================================='
        )

    # ====================================================================
    # BRAKE REQUEST
    # ====================================================================

    def brake_request_callback(self, msg: Float64):

        requested = msg.data

        # Negative deceleration requests do not make sense through this
        # interface.
        if requested < 0.0:
            requested = 0.0

        # Do not allow upstream nodes to request more than the configured
        # physical deceleration target.
        requested = min(
            requested,
            self.maximum_deceleration_request
        )

        self.requested_deceleration = requested

        self.last_request_time = self.get_clock().now()

    # ====================================================================
    # ODOMETRY
    # ====================================================================

    def odom_callback(self, msg: Odometry):

        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y

        speed = math.sqrt(
            (vx * vx) +
            (vy * vy)
        )

        now = self.get_clock().now()

        if (
            self.previous_speed is not None
            and self.previous_odom_time is not None
        ):

            dt = (
                now - self.previous_odom_time
            ).nanoseconds / 1e9

            if dt > 0.0001:

                acceleration = (
                    speed - self.previous_speed
                ) / dt

                # We represent braking/deceleration as a POSITIVE value.
                #
                # Example:
                #
                # acceleration = -2.0 m/s^2
                #
                # measured_deceleration = +2.0 m/s^2
                measured_deceleration = max(
                    0.0,
                    -acceleration
                )

                alpha = self.deceleration_filter_alpha

                self.filtered_deceleration = (
                    alpha * measured_deceleration
                    +
                    (1.0 - alpha)
                    * self.filtered_deceleration
                )

        self.current_speed = speed

        self.previous_speed = speed

        self.previous_odom_time = now

    # ====================================================================
    # REQUEST WATCHDOG
    # ====================================================================

    def request_is_fresh(self) -> bool:

        if self.last_request_time is None:
            return False

        now = self.get_clock().now()

        age = (
            now - self.last_request_time
        ).nanoseconds / 1e9

        return age <= self.request_timeout

    # ====================================================================
    # CURRENT CLAMP
    # ====================================================================

    def clamp_current(self, current: float) -> float:

        return max(
            self.minimum_brake_current,
            min(
                current,
                self.maximum_brake_current
            )
        )

    # ====================================================================
    # CONTROL LOOP
    # ====================================================================

    def control_loop(self):

        now = self.get_clock().now()

        dt = (
            now - self.last_control_time
        ).nanoseconds / 1e9

        self.last_control_time = now

        # ------------------------------------------------------------
        # NO FRESH BRAKE REQUEST
        # ------------------------------------------------------------

        if not self.request_is_fresh():

            self.integral_error = 0.0

            output = Float64()
            output.data = 0.0

            self.brake_output_pub.publish(
                output
            )

            return

        requested_decel = self.requested_deceleration

        # ------------------------------------------------------------
        # ZERO REQUEST
        # ------------------------------------------------------------

        if requested_decel <= 0.0:

            self.integral_error = 0.0

            output = Float64()
            output.data = 0.0

            self.brake_output_pub.publish(
                output
            )

            return

        # ------------------------------------------------------------
        # FEEDFORWARD
        # ------------------------------------------------------------

        feedforward_current = (
            requested_decel
            * self.amps_per_mps2
        )

        brake_current = feedforward_current

        # ------------------------------------------------------------
        # OPTIONAL CLOSED-LOOP CORRECTION
        # ------------------------------------------------------------

        if (
            self.enable_closed_loop
            and self.current_speed
            >= self.minimum_speed_for_feedback
        ):

            error = (
                requested_decel
                - self.filtered_deceleration
            )

            if dt > 0.0:

                self.integral_error += (
                    error * dt
                )

            self.integral_error = max(
                -self.integral_limit,
                min(
                    self.integral_error,
                    self.integral_limit
                )
            )

            proportional_correction = (
                self.kp * error
            )

            integral_correction = (
                self.ki
                * self.integral_error
            )

            brake_current += (
                proportional_correction
                + integral_correction
            )

        else:

            # Do not accumulate integral while feedback is disabled.
            self.integral_error = 0.0

        # ------------------------------------------------------------
        # SAFETY CLAMP
        # ------------------------------------------------------------

        brake_current = self.clamp_current(
            brake_current
        )

        # ------------------------------------------------------------
        # OUTPUT
        # ------------------------------------------------------------

        output = Float64()
        output.data = brake_current

        self.brake_output_pub.publish(
            output
        )


def main(args=None):

    rclpy.init(args=args)

    node = BrakeController()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()