#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node

from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64


class SpeedController(Node):
    """
    Reusable longitudinal speed controller for the F1TENTH car.

    INPUTS
    ======

    /drive_request
        AckermannDriveStamped

        Produced by Pure Pursuit, RRT, FTG, etc.

        drive.speed:
            desired vehicle speed [m/s]

        drive.steering_angle:
            desired steering angle [rad]


    /odom
        Current vehicle velocity.


    OUTPUTS
    =======

    /drive
        AckermannDriveStamped

        Sent toward ackermann_mux.

        Steering passes through unchanged.

        Speed passes through during normal speed-control operation.


    /brake/request
        Float64

        Desired positive deceleration magnitude [m/s^2].

        This is NOT amps.

        brake_controller converts this request into motor brake current.


    DESIGN
    ======

    NORMAL MODE:

        current speed <= target speed + engage threshold

        -> /brake/request = 0
        -> normal /drive speed command


    BRAKE MODE:

        current speed significantly above target speed

        -> calculate speed error
        -> convert error into requested deceleration
        -> publish /brake/request

        The downstream motor arbiter then prevents VESC speed packets
        from fighting brake-current packets.


    HYSTERESIS
    ==========

    A separate brake-engage and brake-release threshold prevents rapid:

        BRAKE
        SPEED
        BRAKE
        SPEED

    switching near the target velocity.
    """

    def __init__(self):
        super().__init__('speed_controller')

        # ================================================================
        # PARAMETERS - TOPICS
        # ================================================================

        self.declare_parameter(
            'drive_request_topic',
            '/drive_request'
        )

        self.declare_parameter(
            'drive_output_topic',
            '/drive'
        )

        self.declare_parameter(
            'brake_request_topic',
            '/brake/request'
        )

        self.declare_parameter(
            'odom_topic',
            '/odom'
        )

        # ================================================================
        # PARAMETERS - CONTROL
        # ================================================================

        self.declare_parameter(
            'control_rate',
            100.0
        )

        self.declare_parameter(
            'request_timeout',
            0.20
        )

        # Speed error required before active braking begins.
        self.declare_parameter(
            'brake_engage_error',
            0.20
        )

        # Brake releases only after error becomes smaller than this.
        #
        # Must normally be lower than brake_engage_error.
        self.declare_parameter(
            'brake_release_error',
            0.05
        )

        # Converts excess speed into desired deceleration.
        #
        # Example:
        #
        # 1.0 m/s too fast
        # × 2.0
        # = request 2.0 m/s^2 braking
        self.declare_parameter(
            'deceleration_gain',
            2.0
        )

        self.declare_parameter(
            'minimum_deceleration_request',
            0.50
        )

        self.declare_parameter(
            'maximum_deceleration_request',
            5.0
        )

        self.declare_parameter(
            'maximum_speed',
            5.0
        )

        self.declare_parameter(
            'minimum_speed',
            0.0
        )

        # ================================================================
        # LOAD PARAMETERS
        # ================================================================

        self.drive_request_topic = (
            self.get_parameter('drive_request_topic')
            .get_parameter_value()
            .string_value
        )

        self.drive_output_topic = (
            self.get_parameter('drive_output_topic')
            .get_parameter_value()
            .string_value
        )

        self.brake_request_topic = (
            self.get_parameter('brake_request_topic')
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

        self.request_timeout = (
            self.get_parameter('request_timeout')
            .get_parameter_value()
            .double_value
        )

        self.brake_engage_error = (
            self.get_parameter('brake_engage_error')
            .get_parameter_value()
            .double_value
        )

        self.brake_release_error = (
            self.get_parameter('brake_release_error')
            .get_parameter_value()
            .double_value
        )

        self.deceleration_gain = (
            self.get_parameter('deceleration_gain')
            .get_parameter_value()
            .double_value
        )

        self.minimum_deceleration_request = (
            self.get_parameter('minimum_deceleration_request')
            .get_parameter_value()
            .double_value
        )

        self.maximum_deceleration_request = (
            self.get_parameter('maximum_deceleration_request')
            .get_parameter_value()
            .double_value
        )

        self.maximum_speed = (
            self.get_parameter('maximum_speed')
            .get_parameter_value()
            .double_value
        )

        self.minimum_speed = (
            self.get_parameter('minimum_speed')
            .get_parameter_value()
            .double_value
        )

        # ================================================================
        # INTERNAL STATE
        # ================================================================

        self.latest_drive_request = None
        self.last_drive_request_time = None

        self.current_speed = 0.0

        self.brake_mode_active = False

        # ================================================================
        # SUBSCRIBERS
        # ================================================================

        self.drive_request_sub = self.create_subscription(
            AckermannDriveStamped,
            self.drive_request_topic,
            self.drive_request_callback,
            10
        )

        self.odom_sub = self.create_subscription(
            Odometry,
            self.odom_topic,
            self.odom_callback,
            20
        )

        # ================================================================
        # PUBLISHERS
        # ================================================================

        self.drive_pub = self.create_publisher(
            AckermannDriveStamped,
            self.drive_output_topic,
            10
        )

        self.brake_request_pub = self.create_publisher(
            Float64,
            self.brake_request_topic,
            10
        )

        # ================================================================
        # TIMER
        # ================================================================

        period = 1.0 / self.control_rate

        self.control_timer = self.create_timer(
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
            'Speed Controller started'
        )

        self.get_logger().info(
            f'Drive request input: {self.drive_request_topic}'
        )

        self.get_logger().info(
            f'Drive output: {self.drive_output_topic}'
        )

        self.get_logger().info(
            f'Brake request: {self.brake_request_topic}'
        )

        self.get_logger().info(
            f'Odometry: {self.odom_topic}'
        )

        self.get_logger().info(
            f'Deceleration gain: {self.deceleration_gain:.2f}'
        )

        self.get_logger().info(
            '==================================================='
        )

    # ====================================================================
    # DRIVE REQUEST
    # ====================================================================

    def drive_request_callback(
        self,
        msg: AckermannDriveStamped
    ):

        # Make a new message so we do not retain a reference that may
        # later be modified elsewhere.
        request = AckermannDriveStamped()

        request.header = msg.header

        request.drive.steering_angle = (
            msg.drive.steering_angle
        )

        request.drive.steering_angle_velocity = (
            msg.drive.steering_angle_velocity
        )

        requested_speed = msg.drive.speed

        requested_speed = max(
            self.minimum_speed,
            min(
                requested_speed,
                self.maximum_speed
            )
        )

        request.drive.speed = requested_speed

        request.drive.acceleration = (
            msg.drive.acceleration
        )

        request.drive.jerk = (
            msg.drive.jerk
        )

        self.latest_drive_request = request

        self.last_drive_request_time = (
            self.get_clock().now()
        )

    # ====================================================================
    # ODOMETRY
    # ====================================================================

    def odom_callback(
        self,
        msg: Odometry
    ):

        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y

        self.current_speed = math.sqrt(
            vx * vx
            +
            vy * vy
        )

    # ====================================================================
    # WATCHDOG
    # ====================================================================

    def request_is_fresh(self) -> bool:

        if self.last_drive_request_time is None:
            return False

        now = self.get_clock().now()

        age = (
            now - self.last_drive_request_time
        ).nanoseconds / 1e9

        return age <= self.request_timeout

    # ====================================================================
    # BRAKE REQUEST OUTPUT
    # ====================================================================

    def publish_brake_request(
        self,
        requested_deceleration: float
    ):

        msg = Float64()

        msg.data = requested_deceleration

        self.brake_request_pub.publish(
            msg
        )

    # ====================================================================
    # CONTROL LOOP
    # ====================================================================

    def control_loop(self):

        # ------------------------------------------------------------
        # NO FRESH DRIVE REQUEST
        # ------------------------------------------------------------
        #
        # Important:
        #
        # We DO NOT continue publishing /drive forever.
        #
        # This allows ackermann_mux to time this navigation source out.
        #
        # We explicitly release our brake request so this controller
        # cannot keep braking if its upstream planner disappears.
        # ------------------------------------------------------------

        if not self.request_is_fresh():

            self.publish_brake_request(
                0.0
            )

            if self.brake_mode_active:

                self.get_logger().info(
                    'Drive request stale - releasing brake mode'
                )

                self.brake_mode_active = False

            return

        request = self.latest_drive_request

        target_speed = request.drive.speed

        # Positive error means:
        #
        # vehicle is going FASTER than requested.
        speed_excess = (
            self.current_speed
            -
            target_speed
        )

        # ============================================================
        # BRAKE-MODE HYSTERESIS
        # ============================================================

        if self.brake_mode_active:

            # Stay in brake mode until we get sufficiently close to
            # the requested target.
            if speed_excess <= self.brake_release_error:

                self.brake_mode_active = False

                self.get_logger().info(
                    'BRAKE MODE RELEASED'
                )

        else:

            # Enter brake mode only after exceeding the larger
            # engage threshold.
            if speed_excess >= self.brake_engage_error:

                self.brake_mode_active = True

                self.get_logger().warn(
                    'BRAKE MODE REQUESTED'
                )

        # ============================================================
        # BRAKE MODE
        # ============================================================

        if self.brake_mode_active:

            requested_deceleration = (
                speed_excess
                *
                self.deceleration_gain
            )

            requested_deceleration = max(
                self.minimum_deceleration_request,
                requested_deceleration
            )

            requested_deceleration = min(
                requested_deceleration,
                self.maximum_deceleration_request
            )

            self.publish_brake_request(
                requested_deceleration
            )

            # We still publish the Ackermann command so steering
            # remains available while braking.
            #
            # Motor speed packets generated downstream will be blocked
            # by the motor_arbiter while brake current is active.
            self.drive_pub.publish(
                request
            )

            return

        # ============================================================
        # NORMAL SPEED MODE
        # ============================================================

        self.publish_brake_request(
            0.0
        )

        self.drive_pub.publish(
            request
        )


def main(args=None):

    rclpy.init(args=args)

    node = SpeedController()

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