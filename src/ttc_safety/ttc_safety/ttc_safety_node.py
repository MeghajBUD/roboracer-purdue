#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64, Bool
from ackermann_msgs.msg import AckermannDriveStamped


class TTCSafety(Node):

    def __init__(self):

        super().__init__('ttc_safety')

        # ================================================================
        # TOPICS
        # ================================================================

        self.declare_parameter(
            'scan_topic',
            '/scan'
        )

        self.declare_parameter(
            'odom_topic',
            '/odom'
        )

        self.declare_parameter(
            'command_topic',
            '/ackermann_cmd'
        )

        self.declare_parameter(
            'brake_request_topic',
            '/safety/brake_request'
        )

        self.declare_parameter(
            'ttc_diagnostic_topic',
            '/ttc/min_ttc'
        )

        self.declare_parameter(
            'active_topic',
            '/ttc/active'
        )

        # ================================================================
        # TTC SETTINGS
        # ================================================================

        self.declare_parameter(
            'front_fov_degrees',
            30.0
        )

        self.declare_parameter(
            'ttc_engage_threshold',
            1.0
        )

        self.declare_parameter(
            'ttc_release_threshold',
            2.0
        )

        self.declare_parameter(
            'minimum_vehicle_speed',
            0.60
        )

        self.declare_parameter(
            'minimum_valid_range',
            0.05
        )

        self.declare_parameter(
            'minimum_dangerous_beams',
            3
        )

        # ================================================================
        # DISTANCE SETTINGS
        # ================================================================

        self.declare_parameter(
            'safety_distance',
            0.30
        )

        self.declare_parameter(
            'hard_stop_distance',
            0.20
        )

        self.declare_parameter(
            'release_distance',
            1.00
        )

        self.declare_parameter(
            'clear_scans_required',
            5
        )

        # ================================================================
        # SAFETY LATCH
        # ================================================================

        self.declare_parameter(
            'minimum_brake_hold_time',
            0.50
        )

        # ================================================================
        # BRAKE REQUEST
        # ================================================================

        self.declare_parameter(
            'minimum_brake_request',
            1.0
        )

        self.declare_parameter(
            'maximum_brake_request',
            30.0
        )

        # ================================================================
        # REVERSE ESCAPE
        # ================================================================

        self.declare_parameter(
            'enable_reverse_escape',
            True
        )

        self.declare_parameter(
            'reverse_escape_speed_threshold',
            -0.05
        )

        self.declare_parameter(
            'reverse_escape_max_vehicle_speed',
            0.30
        )

        self.declare_parameter(
            'command_timeout',
            0.25
        )

        # ================================================================
        # LOAD TOPICS
        # ================================================================

        self.scan_topic = (
            self.get_parameter('scan_topic')
            .get_parameter_value()
            .string_value
        )

        self.odom_topic = (
            self.get_parameter('odom_topic')
            .get_parameter_value()
            .string_value
        )

        self.command_topic = (
            self.get_parameter('command_topic')
            .get_parameter_value()
            .string_value
        )

        self.brake_request_topic = (
            self.get_parameter('brake_request_topic')
            .get_parameter_value()
            .string_value
        )

        self.ttc_diagnostic_topic = (
            self.get_parameter('ttc_diagnostic_topic')
            .get_parameter_value()
            .string_value
        )

        self.active_topic = (
            self.get_parameter('active_topic')
            .get_parameter_value()
            .string_value
        )

        # ================================================================
        # LOAD TTC SETTINGS
        # ================================================================

        self.front_fov_degrees = (
            self.get_parameter('front_fov_degrees')
            .get_parameter_value()
            .double_value
        )

        self.front_fov_radians = math.radians(
            self.front_fov_degrees
        )

        self.ttc_engage_threshold = (
            self.get_parameter('ttc_engage_threshold')
            .get_parameter_value()
            .double_value
        )

        self.ttc_release_threshold = (
            self.get_parameter('ttc_release_threshold')
            .get_parameter_value()
            .double_value
        )

        self.minimum_vehicle_speed = (
            self.get_parameter('minimum_vehicle_speed')
            .get_parameter_value()
            .double_value
        )

        self.minimum_valid_range = (
            self.get_parameter('minimum_valid_range')
            .get_parameter_value()
            .double_value
        )

        self.minimum_dangerous_beams = (
            self.get_parameter('minimum_dangerous_beams')
            .get_parameter_value()
            .integer_value
        )

        # ================================================================
        # LOAD DISTANCE SETTINGS
        # ================================================================

        self.safety_distance = (
            self.get_parameter('safety_distance')
            .get_parameter_value()
            .double_value
        )

        self.hard_stop_distance = (
            self.get_parameter('hard_stop_distance')
            .get_parameter_value()
            .double_value
        )

        self.release_distance = (
            self.get_parameter('release_distance')
            .get_parameter_value()
            .double_value
        )

        self.clear_scans_required = (
            self.get_parameter('clear_scans_required')
            .get_parameter_value()
            .integer_value
        )

        # ================================================================
        # LOAD LATCH SETTINGS
        # ================================================================

        self.minimum_brake_hold_time = (
            self.get_parameter('minimum_brake_hold_time')
            .get_parameter_value()
            .double_value
        )

        # ================================================================
        # LOAD BRAKE SETTINGS
        # ================================================================

        self.minimum_brake_request = (
            self.get_parameter('minimum_brake_request')
            .get_parameter_value()
            .double_value
        )

        self.maximum_brake_request = (
            self.get_parameter('maximum_brake_request')
            .get_parameter_value()
            .double_value
        )

        # ================================================================
        # LOAD REVERSE ESCAPE
        # ================================================================

        self.enable_reverse_escape = (
            self.get_parameter('enable_reverse_escape')
            .get_parameter_value()
            .bool_value
        )

        self.reverse_escape_speed_threshold = (
            self.get_parameter('reverse_escape_speed_threshold')
            .get_parameter_value()
            .double_value
        )

        self.reverse_escape_max_vehicle_speed = (
            self.get_parameter('reverse_escape_max_vehicle_speed')
            .get_parameter_value()
            .double_value
        )

        self.command_timeout = (
            self.get_parameter('command_timeout')
            .get_parameter_value()
            .double_value
        )

        # ================================================================
        # STATE
        # ================================================================

        self.current_longitudinal_speed = 0.0

        self.current_speed_magnitude = 0.0

        self.commanded_speed = 0.0

        self.last_command_time = None

        self.safety_active = False

        self.reverse_escape_active = False

        self.safety_activation_time = None

        self.clear_scan_count = 0

        # ================================================================
        # SUBSCRIBERS
        # ================================================================

        self.odom_sub = self.create_subscription(
            Odometry,
            self.odom_topic,
            self.odom_callback,
            20
        )

        self.command_sub = self.create_subscription(
            AckermannDriveStamped,
            self.command_topic,
            self.command_callback,
            20
        )

        self.scan_sub = self.create_subscription(
            LaserScan,
            self.scan_topic,
            self.scan_callback,
            20
        )

        # ================================================================
        # PUBLISHERS
        # ================================================================

        self.brake_request_pub = self.create_publisher(
            Float64,
            self.brake_request_topic,
            10
        )

        self.ttc_pub = self.create_publisher(
            Float64,
            self.ttc_diagnostic_topic,
            10
        )

        self.active_pub = self.create_publisher(
            Bool,
            self.active_topic,
            10
        )

        # ================================================================
        # STARTUP LOG
        # ================================================================

        self.get_logger().info(
            '==================================================='
        )

        self.get_logger().info(
            'TTC Safety started'
        )

        self.get_logger().info(
            f'Front FOV: {self.front_fov_degrees:.1f} deg'
        )

        self.get_logger().info(
            f'TTC engage: {self.ttc_engage_threshold:.2f} sec'
        )

        self.get_logger().info(
            f'TTC release: {self.ttc_release_threshold:.2f} sec'
        )

        self.get_logger().info(
            f'Release distance: {self.release_distance:.2f} m'
        )

        self.get_logger().info(
            f'Min brake hold: {self.minimum_brake_hold_time:.2f} sec'
        )

        self.get_logger().info(
            f'Reverse escape: {self.enable_reverse_escape}'
        )

        self.get_logger().info(
            '==================================================='
        )

    # ====================================================================
    # ODOM
    # ====================================================================

    def odom_callback(
        self,
        msg: Odometry
    ):

        vx = msg.twist.twist.linear.x

        self.current_longitudinal_speed = vx

        self.current_speed_magnitude = abs(vx)

    # ====================================================================
    # COMMAND
    # ====================================================================

    def command_callback(
        self,
        msg: AckermannDriveStamped
    ):

        self.commanded_speed = msg.drive.speed

        self.last_command_time = (
            self.get_clock().now()
        )

    # ====================================================================
    # COMMAND WATCHDOG
    # ====================================================================

    def command_is_fresh(
        self
    ) -> bool:

        if self.last_command_time is None:
            return False

        age = (
            self.get_clock().now()
            -
            self.last_command_time
        ).nanoseconds / 1e9

        return (
            age
            <=
            self.command_timeout
        )

    # ====================================================================
    # REVERSE ESCAPE
    # ====================================================================

    def reverse_escape_allowed(
        self
    ) -> bool:

        if not self.enable_reverse_escape:
            return False

        if not self.command_is_fresh():
            return False

        reverse_requested = (
            self.commanded_speed
            <=
            self.reverse_escape_speed_threshold
        )

        nearly_stopped = (
            self.current_speed_magnitude
            <=
            self.reverse_escape_max_vehicle_speed
        )

        return (
            reverse_requested
            and
            nearly_stopped
        )

    # ====================================================================
    # SAFETY HOLD TIMER
    # ====================================================================

    def minimum_hold_complete(
        self
    ) -> bool:

        if self.safety_activation_time is None:
            return False

        elapsed = (
            self.get_clock().now()
            -
            self.safety_activation_time
        ).nanoseconds / 1e9

        return (
            elapsed
            >=
            self.minimum_brake_hold_time
        )

    # ====================================================================
    # ACTIVATE SAFETY
    # ====================================================================

    def activate_safety(
        self
    ):

        if self.safety_active:
            return

        self.safety_active = True

        self.safety_activation_time = (
            self.get_clock().now()
        )

        self.clear_scan_count = 0

    # ====================================================================
    # RELEASE SAFETY
    # ====================================================================

    def release_safety(
        self
    ):

        self.safety_active = False

        self.safety_activation_time = None

        self.clear_scan_count = 0

    # ====================================================================
    # OUTPUT HELPERS
    # ====================================================================

    def publish_brake_request(
        self,
        value: float
    ):

        msg = Float64()

        msg.data = float(value)

        self.brake_request_pub.publish(
            msg
        )

    def publish_ttc(
        self,
        value: float
    ):

        msg = Float64()

        msg.data = float(value)

        self.ttc_pub.publish(
            msg
        )

    def publish_active(
        self,
        value: bool
    ):

        msg = Bool()

        msg.data = bool(value)

        self.active_pub.publish(
            msg
        )

    # ====================================================================
    # BRAKE CALCULATION
    # ====================================================================

    def calculate_required_deceleration(
        self,
        obstacle_distance: float
    ) -> float:

        usable_distance = (
            obstacle_distance
            -
            self.safety_distance
        )

        usable_distance = max(
            usable_distance,
            0.05
        )

        forward_speed = max(
            0.0,
            self.current_longitudinal_speed
        )

        required_deceleration = (
            forward_speed
            *
            forward_speed
        ) / (
            2.0
            *
            usable_distance
        )

        required_deceleration = max(
            required_deceleration,
            self.minimum_brake_request
        )

        required_deceleration = min(
            required_deceleration,
            self.maximum_brake_request
        )

        return required_deceleration

    # ====================================================================
    # LASER SCAN
    # ====================================================================

    def scan_callback(
        self,
        scan: LaserScan
    ):

        # ================================================================
        # REVERSE ESCAPE
        # ================================================================

        if self.reverse_escape_allowed():

            if self.safety_active:

                self.release_safety()

            if not self.reverse_escape_active:

                self.get_logger().warn(
                    'FRONT TTC REVERSE ESCAPE ACTIVE'
                )

            self.reverse_escape_active = True

            self.publish_brake_request(
                0.0
            )

            self.publish_active(
                False
            )

            self.publish_ttc(
                -1.0
            )

            return

        if self.reverse_escape_active:

            self.reverse_escape_active = False

            self.get_logger().info(
                'FRONT TTC REVERSE ESCAPE RELEASED'
            )

        # ================================================================
        # SCAN VARIABLES
        # ================================================================

        minimum_ttc = float('inf')

        minimum_ttc_range = float('inf')

        minimum_front_range = float('inf')

        dangerous_beam_count = 0

        hard_stop_detected = False

        angle = scan.angle_min

        half_fov = (
            self.front_fov_radians
            /
            2.0
        )

        forward_speed = max(
            0.0,
            self.current_longitudinal_speed
        )

        # ================================================================
        # PROCESS LIDAR
        # ================================================================

        for distance in scan.ranges:

            # ------------------------------------------------------------
            # FOV
            # ------------------------------------------------------------

            if abs(angle) > half_fov:

                angle += scan.angle_increment
                continue

            # ------------------------------------------------------------
            # VALID RANGE
            # ------------------------------------------------------------

            if not math.isfinite(distance):

                angle += scan.angle_increment
                continue

            effective_min_range = max(
                scan.range_min,
                self.minimum_valid_range
            )

            if distance < effective_min_range:

                angle += scan.angle_increment
                continue

            if distance > scan.range_max:

                angle += scan.angle_increment
                continue

            # ------------------------------------------------------------
            # CLOSEST FRONT OBJECT
            # ------------------------------------------------------------

            minimum_front_range = min(
                minimum_front_range,
                distance
            )

            # ------------------------------------------------------------
            # HARD STOP
            # ------------------------------------------------------------

            if distance <= self.hard_stop_distance:

                hard_stop_detected = True

            # ------------------------------------------------------------
            # TTC CALCULATION ONLY WHEN MOVING FORWARD FAST ENOUGH
            # ------------------------------------------------------------

            if (
                forward_speed
                <
                self.minimum_vehicle_speed
            ):

                angle += scan.angle_increment
                continue

            closing_velocity = (
                forward_speed
                *
                math.cos(angle)
            )

            if closing_velocity <= 0.0:

                angle += scan.angle_increment
                continue

            ttc = (
                distance
                /
                closing_velocity
            )

            if ttc < minimum_ttc:

                minimum_ttc = ttc

                minimum_ttc_range = distance

            if (
                ttc
                <=
                self.ttc_engage_threshold
            ):

                dangerous_beam_count += 1

            angle += scan.angle_increment

        # ================================================================
        # DIAGNOSTIC TTC
        # ================================================================

        if math.isfinite(
            minimum_ttc
        ):

            self.publish_ttc(
                minimum_ttc
            )

        else:

            self.publish_ttc(
                -1.0
            )

        # ================================================================
        # HARD STOP
        # ================================================================

        if hard_stop_detected:

            if not self.safety_active:

                self.activate_safety()

                self.get_logger().warn(
                    'TTC SAFETY ACTIVE - HARD STOP DISTANCE'
                )

            self.clear_scan_count = 0

            self.publish_brake_request(
                self.maximum_brake_request
            )

            self.publish_active(
                True
            )

            return

        # ================================================================
        # INITIAL TTC ENGAGEMENT
        # ================================================================

        if not self.safety_active:

            should_activate = (
                dangerous_beam_count
                >=
                self.minimum_dangerous_beams
                and
                math.isfinite(minimum_ttc)
                and
                minimum_ttc
                <=
                self.ttc_engage_threshold
            )

            if should_activate:

                self.activate_safety()

                self.get_logger().warn(
                    f'TTC SAFETY ACTIVE: '
                    f'TTC={minimum_ttc:.3f}s'
                )

        # ================================================================
        # LATCHED RELEASE LOGIC
        # ================================================================

        if self.safety_active:

            # ------------------------------------------------------------
            # CONDITION 1:
            # MUST FINISH MINIMUM HOLD PERIOD
            # ------------------------------------------------------------

            hold_complete = (
                self.minimum_hold_complete()
            )

            # ------------------------------------------------------------
            # CONDITION 2:
            # TTC MUST ACTUALLY BE SAFE
            # ------------------------------------------------------------
            #
            # If TTC is still valid, it must be ABOVE release threshold.
            #
            # If vehicle has slowed below minimum TTC speed, TTC becomes
            # invalid. In that case we do NOT automatically assume safe.
            # Distance still has to prove the obstacle is gone.
            # ------------------------------------------------------------

            if math.isfinite(
                minimum_ttc
            ):

                ttc_is_safe = (
                    minimum_ttc
                    >=
                    self.ttc_release_threshold
                )

            else:

                ttc_is_safe = True

            # ------------------------------------------------------------
            # CONDITION 3:
            # PHYSICAL OBSTACLE MUST BE FAR ENOUGH AWAY
            # ------------------------------------------------------------

            front_is_clear = (
                math.isfinite(
                    minimum_front_range
                )
                and
                minimum_front_range
                >=
                self.release_distance
            )

            # ------------------------------------------------------------
            # ALL CONDITIONS MUST PASS
            # ------------------------------------------------------------

            safe_release_scan = (
                hold_complete
                and
                ttc_is_safe
                and
                front_is_clear
            )

            if safe_release_scan:

                self.clear_scan_count += 1

            else:

                self.clear_scan_count = 0

            # ------------------------------------------------------------
            # RELEASE ONLY AFTER MULTIPLE CONSECUTIVE SAFE SCANS
            # ------------------------------------------------------------

            if (
                self.clear_scan_count
                >=
                self.clear_scans_required
            ):

                self.release_safety()

                self.get_logger().info(
                    'TTC SAFETY RELEASED - '
                    'TTC SAFE AND FRONT CLEAR'
                )

        # ================================================================
        # BRAKE OUTPUT
        # ================================================================

        if self.safety_active:

            # ------------------------------------------------------------
            # WHILE TTC IS VALID, USE ITS OBSTACLE
            # ------------------------------------------------------------

            if math.isfinite(
                minimum_ttc_range
            ):

                obstacle_distance = (
                    minimum_ttc_range
                )

            # ------------------------------------------------------------
            # ONCE CAR SLOWS DOWN, CONTINUE USING FRONT RANGE
            # ------------------------------------------------------------

            elif math.isfinite(
                minimum_front_range
            ):

                obstacle_distance = (
                    minimum_front_range
                )

            else:

                # No trustworthy range available.
                #
                # Safety remains latched rather than accidentally
                # returning control to speed.
                self.publish_brake_request(
                    self.minimum_brake_request
                )

                self.publish_active(
                    True
                )

                return

            requested_deceleration = (
                self.calculate_required_deceleration(
                    obstacle_distance
                )
            )

            self.publish_brake_request(
                requested_deceleration
            )

            self.publish_active(
                True
            )

        else:

            self.publish_brake_request(
                0.0
            )

            self.publish_active(
                False
            )


def main(
    args=None
):

    rclpy.init(
        args=args
    )

    node = TTCSafety()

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