#!/usr/bin/env python3

import math
import time
from collections import deque

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node

from std_msgs.msg import Float64
from nav_msgs.msg import Odometry


class BrakeController(Node):
    """
    Reusable F1TENTH brake controller.

    ================================================================
    INPUT
    ================================================================

    /brake/request
        std_msgs/Float64

        Positive desired vehicle deceleration magnitude.

        Units:
            m/s^2

        Examples:
            0.0 -> no braking
            1.0 -> request 1 m/s^2 deceleration
            2.0 -> request 2 m/s^2 deceleration
            4.0 -> request 4 m/s^2 deceleration


    ================================================================
    OUTPUT
    ================================================================

    /brake_controller/output
        std_msgs/Float64

        Positive VESC motor braking current.

        Units:
            amps


    ================================================================
    DIAGNOSTIC OUTPUT
    ================================================================

    /brake_controller/measured_deceleration
        std_msgs/Float64

        Measured vehicle deceleration calculated from /odom.

        Units:
            m/s^2

        Positive values mean the vehicle is slowing down.


    ================================================================
    MEASUREMENT METHOD
    ================================================================

    Instead of differentiating consecutive odometry samples:

        dv / tiny_dt

    which can generate huge noisy spikes, we measure velocity change
    across a configurable time window.

    Example:

        speed 0.15 sec ago = 1.40 m/s
        speed now          = 0.95 m/s

        deceleration =
            (1.40 - 0.95) / 0.15

        deceleration =
            3.0 m/s^2

    This is substantially more stable for real vehicle odometry.


    ================================================================
    BRAKE CONTROL
    ================================================================

    Feedforward:

        requested_deceleration
                *
        amps_per_mps2
                =
        motor_brake_current


    Optional closed-loop correction:

        requested_deceleration
                -
        measured_deceleration
                ↓
             PI correction
                ↓
        feedforward + correction
                ↓
        final brake current


    ================================================================
    ARCHITECTURE
    ================================================================

    speed_controller
            ↓
    /brake/request
            ↓
    brake_controller
            ↓
    /brake_controller/output
            ↓
    motor_arbiter
            ↓
    /commands/motor/brake
            ↓
           VESC
    """

    def __init__(self):
        super().__init__('brake_controller')

        # ================================================================
        # PARAMETERS - TOPICS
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
            'measured_deceleration_topic',
            '/brake_controller/measured_deceleration'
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

        # Current calibration.
        #
        # Keep this at 4.0 for now.
        #
        # We will recalibrate AFTER measured deceleration becomes reliable.
        self.declare_parameter(
            'amps_per_mps2',
            4.0
        )

        self.declare_parameter(
            'minimum_brake_current',
            0.0
        )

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

        # ================================================================
        # PARAMETERS - CLOSED LOOP
        # ================================================================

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

        # ================================================================
        # PARAMETERS - DECELERATION MEASUREMENT
        # ================================================================

        # How much real time is used when calculating velocity change.
        #
        # 0.15 sec is a good starting point.
        self.declare_parameter(
            'deceleration_measurement_window',
            0.15
        )

        # Additional low-pass smoothing applied AFTER the windowed
        # deceleration calculation.
        self.declare_parameter(
            'deceleration_filter_alpha',
            0.20
        )

        # Anything below this is treated as exactly zero.
        self.declare_parameter(
            'deceleration_zero_threshold',
            0.01
        )

        # Closed-loop correction is disabled below this speed.
        self.declare_parameter(
            'minimum_speed_for_feedback',
            0.10
        )

        # ================================================================
        # LOAD PARAMETERS - TOPICS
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

        self.measured_deceleration_topic = (
            self.get_parameter('measured_deceleration_topic')
            .get_parameter_value()
            .string_value
        )

        self.odom_topic = (
            self.get_parameter('odom_topic')
            .get_parameter_value()
            .string_value
        )

        # ================================================================
        # LOAD PARAMETERS - CONTROL
        # ================================================================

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

        # ================================================================
        # LOAD PARAMETERS - CLOSED LOOP
        # ================================================================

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

        # ================================================================
        # LOAD PARAMETERS - DECELERATION MEASUREMENT
        # ================================================================

        self.deceleration_measurement_window = (
            self.get_parameter('deceleration_measurement_window')
            .get_parameter_value()
            .double_value
        )

        self.deceleration_filter_alpha = (
            self.get_parameter('deceleration_filter_alpha')
            .get_parameter_value()
            .double_value
        )

        self.deceleration_zero_threshold = (
            self.get_parameter('deceleration_zero_threshold')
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

        # ------------------------------------------------------------
        # ODOMETRY HISTORY
        # ------------------------------------------------------------
        #
        # Stores:
        #
        #     (timestamp_seconds, speed_mps)
        #
        # We use this history to measure velocity change across a
        # meaningful time window instead of between individual messages.
        # ------------------------------------------------------------

        self.speed_history = deque()

        self.filtered_deceleration = 0.0

        # ================================================================
        # PI CONTROLLER STATE
        # ================================================================

        self.integral_error = 0.0

        self.last_control_time = None
        self.max_timer_interval = 0.0
        self.next_timing_log = 0.0
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)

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
        # PUBLISHERS
        # ================================================================

        self.brake_output_pub = self.create_publisher(
            Float64,
            self.brake_output_topic,
            10
        )

        self.measured_deceleration_pub = self.create_publisher(
            Float64,
            self.measured_deceleration_topic,
            10
        )

        # ================================================================
        # CONTROL LOOP
        # ================================================================

        period = 1.0 / self.control_rate

        self.control_timer = self.create_timer(
            period,
            self.control_loop,
            clock=self.steady_clock
        )

        # ================================================================
        # STARTUP LOGGING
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
            f'Measured deceleration: '
            f'{self.measured_deceleration_topic}'
        )

        self.get_logger().info(
            f'Odometry: {self.odom_topic}'
        )

        self.get_logger().info(
            f'Feedforward: '
            f'{self.amps_per_mps2:.2f} A per m/s^2'
        )

        self.get_logger().info(
            f'Deceleration measurement window: '
            f'{self.deceleration_measurement_window:.3f} sec'
        )

        self.get_logger().info(
            f'Deceleration filter alpha: '
            f'{self.deceleration_filter_alpha:.3f}'
        )

        self.get_logger().info(
            f'Deceleration zero threshold: '
            f'{self.deceleration_zero_threshold:.3f} m/s^2'
        )

        self.get_logger().info(
            f'Maximum brake output: '
            f'{self.maximum_brake_current:.1f} A'
        )

        self.get_logger().info(
            f'Closed loop enabled: '
            f'{self.enable_closed_loop}'
        )

        self.get_logger().info(
            '==================================================='
        )

    # ====================================================================
    # BRAKE REQUEST CALLBACK
    # ====================================================================

    def brake_request_callback(
        self,
        msg: Float64
    ):
        """
        Store requested positive deceleration magnitude.
        """

        requested = msg.data

        # Negative values are invalid.
        if requested < 0.0:
            requested = 0.0

        # Clamp upstream request.
        requested = min(
            requested,
            self.maximum_deceleration_request
        )

        self.requested_deceleration = requested

        self.last_request_time = time.monotonic()

    # ====================================================================
    # ODOMETRY CALLBACK
    # ====================================================================

    def odom_callback(
        self,
        msg: Odometry
    ):
        """
        Calculate vehicle speed and stable measured deceleration.

        Instead of:

            acceleration =
                change in speed
                /
                time between two consecutive odom messages

        we compare speed across:

            deceleration_measurement_window

        Example:

            old speed = 1.4 m/s
            new speed = 0.95 m/s
            dt = 0.15 sec

            deceleration =
                (1.4 - 0.95) / 0.15

                = 3.0 m/s^2
        """

        # ================================================================
        # CURRENT SPEED
        # ================================================================

        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y

        speed = math.sqrt(
            (vx * vx)
            +
            (vy * vy)
        )

        self.current_speed = speed

        # ================================================================
        # CURRENT TIME
        # ================================================================

        now_seconds = time.monotonic()

        # ================================================================
        # ADD CURRENT SAMPLE
        # ================================================================

        self.speed_history.append(
            (
                now_seconds,
                speed
            )
        )

        # ================================================================
        # REMOVE VERY OLD SAMPLES
        # ================================================================
        #
        # We keep roughly twice the requested measurement window.
        #
        # Example:
        #
        # measurement window = 0.15 sec
        #
        # history retained ≈ 0.30 sec
        #
        # ================================================================

        maximum_history_age = (
            self.deceleration_measurement_window
            *
            2.0
        )

        while len(self.speed_history) > 2:

            oldest_time = (
                self.speed_history[0][0]
            )

            oldest_age = (
                now_seconds
                -
                oldest_time
            )

            if oldest_age <= maximum_history_age:
                break

            self.speed_history.popleft()

        # ================================================================
        # FIND SAMPLE APPROXIMATELY ONE WINDOW AGO
        # ================================================================

        if len(self.speed_history) < 2:
            return

        target_time = (
            now_seconds
            -
            self.deceleration_measurement_window
        )

        selected_sample = None

        # Find the newest sample that is still older than or equal
        # to our target time.
        for sample in self.speed_history:

            sample_time = sample[0]

            if sample_time <= target_time:
                selected_sample = sample
            else:
                break

        # If we don't yet have enough history to span the requested
        # measurement window, wait for more odometry messages.
        if selected_sample is None:
            return

        old_time = selected_sample[0]
        old_speed = selected_sample[1]

        actual_dt = (
            now_seconds
            -
            old_time
        )

        # Protect against invalid timing.
        if actual_dt <= 0.001:
            return

        # ================================================================
        # WINDOWED ACCELERATION
        # ================================================================

        acceleration = (
            speed
            -
            old_speed
        ) / actual_dt

        # ================================================================
        # CONVERT TO POSITIVE DECELERATION MAGNITUDE
        # ================================================================

        measured_deceleration = max(
            0.0,
            -acceleration
        )

        # ================================================================
        # LOW-PASS FILTER
        # ================================================================

        alpha = (
            self.deceleration_filter_alpha
        )

        self.filtered_deceleration = (
            alpha
            *
            measured_deceleration
            +
            (
                1.0
                -
                alpha
            )
            *
            self.filtered_deceleration
        )

        # ================================================================
        # ZERO DEADBAND
        # ================================================================

        if (
            self.filtered_deceleration
            <
            self.deceleration_zero_threshold
        ):
            self.filtered_deceleration = 0.0

    # ====================================================================
    # REQUEST WATCHDOG
    # ====================================================================

    def request_is_fresh(self) -> bool:
        """
        A brake request must continue arriving.

        This prevents a crashed upstream controller from leaving an old
        brake request active indefinitely.
        """

        if self.last_request_time is None:
            return False

        age = time.monotonic() - self.last_request_time
        return 0.0 <= age <= self.request_timeout

    # ====================================================================
    # BRAKE CURRENT CLAMP
    # ====================================================================

    def clamp_current(
        self,
        current: float
    ) -> float:
        """
        Clamp motor brake current to configured controller limits.
        """

        return max(
            self.minimum_brake_current,
            min(
                current,
                self.maximum_brake_current
            )
        )

    # ====================================================================
    # PUBLISH MEASURED DECELERATION
    # ====================================================================

    def publish_measured_deceleration(
        self
    ):
        """
        Publish measured deceleration diagnostic.

        While enable_closed_loop is false this value is purely diagnostic.
        """

        msg = Float64()

        msg.data = (
            self.filtered_deceleration
        )

        self.measured_deceleration_pub.publish(
            msg
        )

    # ====================================================================
    # MAIN CONTROL LOOP
    # ====================================================================

    def control_loop(
        self
    ):

        now = time.monotonic()
        dt = 1.0 / self.control_rate
        if self.last_control_time is not None:
            dt = now - self.last_control_time
            self.max_timer_interval = max(self.max_timer_interval, dt)
        self.last_control_time = now

        self.publish_control_output(dt)

        # Report substantial scheduling gaps after sending the heartbeat.
        if dt > 5.0 / self.control_rate and now >= self.next_timing_log:
            self.next_timing_log = now + 2.0
            self.get_logger().warning(
                f'Brake controller timer interval={dt:.6f}s, '
                f'max_timer_interval={self.max_timer_interval:.6f}s'
            )

    def publish_control_output(self, dt):

        # ================================================================
        # PUBLISH DIAGNOSTIC EVERY CONTROL CYCLE
        # ================================================================

        self.publish_measured_deceleration()

        # ================================================================
        # NO FRESH REQUEST
        # ================================================================

        if not self.request_is_fresh():

            self.integral_error = 0.0

            output = Float64()

            output.data = 0.0

            self.brake_output_pub.publish(
                output
            )

            return

        requested_decel = (
            self.requested_deceleration
        )

        # ================================================================
        # ZERO REQUEST
        # ================================================================

        if requested_decel <= 0.0:

            self.integral_error = 0.0

            output = Float64()

            output.data = 0.0

            self.brake_output_pub.publish(
                output
            )

            return

        # ================================================================
        # FEEDFORWARD
        # ================================================================

        feedforward_current = (
            requested_decel
            *
            self.amps_per_mps2
        )

        brake_current = (
            feedforward_current
        )

        # ================================================================
        # OPTIONAL CLOSED LOOP
        # ================================================================

        if (
            self.enable_closed_loop
            and
            self.current_speed
            >=
            self.minimum_speed_for_feedback
        ):

            # ------------------------------------------------------------
            # DECELERATION ERROR
            # ------------------------------------------------------------

            error = (
                requested_decel
                -
                self.filtered_deceleration
            )

            # ------------------------------------------------------------
            # INTEGRAL
            # ------------------------------------------------------------

            if dt > 0.0:

                self.integral_error += (
                    error
                    *
                    dt
                )

            # ------------------------------------------------------------
            # ANTI-WINDUP
            # ------------------------------------------------------------

            self.integral_error = max(
                -self.integral_limit,
                min(
                    self.integral_error,
                    self.integral_limit
                )
            )

            # ------------------------------------------------------------
            # PI CORRECTION
            # ------------------------------------------------------------

            proportional_correction = (
                self.kp
                *
                error
            )

            integral_correction = (
                self.ki
                *
                self.integral_error
            )

            brake_current += (
                proportional_correction
                +
                integral_correction
            )

        else:

            # No integral accumulation while closed-loop mode is disabled.
            self.integral_error = 0.0

        # ================================================================
        # CURRENT LIMIT
        # ================================================================

        brake_current = (
            self.clamp_current(
                brake_current
            )
        )

        # ================================================================
        # OUTPUT
        # ================================================================

        output = Float64()

        output.data = (
            brake_current
        )

        self.brake_output_pub.publish(
            output
        )


def main(
    args=None
):

    rclpy.init(
        args=args
    )

    node = BrakeController()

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