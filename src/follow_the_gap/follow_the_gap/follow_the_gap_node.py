#!/usr/bin/env python3

import math
import time

import rclpy

from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from ackermann_msgs.msg import AckermannDriveStamped
from std_msgs.msg import Float64, String


class FollowTheGap(Node):

    """
    F1TENTH Follow the Gap V1.

    Reactive autonomous driving with active deceleration.

    Responsibilities:
        - Process LiDAR measurements.
        - Find the closest obstacle.
        - Apply an obstacle safety bubble.
        - Identify the largest available gap.
        - Calculate target steering.
        - Calculate adaptive target speed.
        - Request physical vehicle deceleration.
        - Monitor required sensor inputs.
        - Respect motor arbiter arming state.

    This node NEVER publishes directly to the VESC.
    """

    def __init__(self):

        super().__init__('follow_the_gap')

        # ============================================================
        # PARAMETERS
        # ============================================================

        defaults = {

            # INPUT TOPICS

            'scan_topic': '/scan',

            'odom_topic': '/odom',

            'motor_state_topic':
                '/motor_arbiter/state',

            # OUTPUT TOPICS

            'drive_topic': '/drive',

            'brake_request_topic':
                '/brake/requested_deceleration',

            'target_speed_topic':
                '/follow_the_gap/target_speed',

            'target_angle_topic':
                '/follow_the_gap/target_angle',

            'clearance_topic':
                '/follow_the_gap/clearance',

            # LIDAR PROCESSING

            'front_fov_degrees': 180.0,

            'maximum_lidar_range': 8.0,

            'minimum_valid_range': 0.05,

            'minimum_valid_beam_fraction': 0.70,

            # GAP DETECTION

            'safety_bubble_radius': 0.30,

            'minimum_gap_distance': 0.60,

            'minimum_gap_width_degrees': 12.0,

            'target_window_degrees': 20.0,

            # STEERING

            'maximum_steering_angle': 0.28,

            'steering_gain': 1.0,

            'steering_filter_alpha': 0.35,

            # SPEED CONTROL

            'maximum_speed': 1.0,

            'corner_speed': 0.60,

            'minimum_command_speed': 0.60,

            'corner_speed_exponent': 1.5,

            # OBSTACLE CLEARANCE

            'forward_clearance_fov_degrees': 30.0,

            'stopping_clearance': 0.45,

            'clearance_deceleration': 1.0,

            # ACTIVE BRAKING

            'enable_active_braking': True,

            'braking_gain': 2.0,

            'speed_error_deadband': 0.10,

            'maximum_deceleration': 5.0,

            # WATCHDOGS

            'scan_timeout': 0.15,

            'odom_timeout': 0.15,

            'motor_state_timeout': 0.15,

            # CONTROL FREQUENCY

            'control_rate': 50.0,

        }

        for name, default in defaults.items():

            self.declare_parameter(name, default)

            setattr(

                self,

                name,

                self.get_parameter(name).value
            )

        # ============================================================
        # PARAMETER VALIDATION
        # ============================================================

        for name in [

            'maximum_lidar_range',

            'minimum_valid_range',

            'minimum_gap_distance',

            'minimum_gap_width_degrees',

            'target_window_degrees',

            'maximum_steering_angle',

            'steering_gain',

            'maximum_speed',

            'minimum_command_speed',

            'corner_speed_exponent',

            'forward_clearance_fov_degrees',

            'clearance_deceleration',

            'braking_gain',

            'maximum_deceleration',

            'scan_timeout',

            'odom_timeout',

            'motor_state_timeout',

            'control_rate',

        ]:

            value = getattr(self, name)

            if not math.isfinite(value) or value <= 0.0:

                raise ValueError(
                    f'Invalid parameter: {name}'
                )

        for name in [

            'corner_speed',

            'safety_bubble_radius',

            'stopping_clearance',

            'speed_error_deadband',

        ]:

            value = getattr(self, name)

            if not math.isfinite(value) or value < 0.0:

                raise ValueError(
                    f'Invalid parameter: {name}'
                )

        if not (

            0.0 < self.front_fov_degrees <= 180.0
        ):

            raise ValueError('Invalid front FOV')

        if not (

            0.0 < self.steering_filter_alpha <= 1.0
        ):

            raise ValueError(
                'Invalid steering filter alpha'
            )

        if not (

            0.0 < self.minimum_valid_beam_fraction <= 1.0
        ):

            raise ValueError(
                'Invalid minimum valid beam fraction'
            )

        if self.corner_speed > self.maximum_speed:

            raise ValueError(
                'Corner speed exceeds maximum speed'
            )

        if self.minimum_command_speed > self.maximum_speed:

            raise ValueError(
                'Minimum command speed exceeds maximum speed'
            )

        if self.maximum_steering_angle > 0.34:

            raise ValueError(
                'Steering limit exceeds configured software range'
            )

        if self.maximum_lidar_range <= self.minimum_valid_range:

            raise ValueError(
                'Invalid LiDAR range configuration'
            )

        if self.maximum_deceleration > 5.0:

            raise ValueError(
                'Maximum deceleration exceeds initial controller limit'
            )

        if (
            self.forward_clearance_fov_degrees
            > self.front_fov_degrees
        ):

            raise ValueError(
                'Forward clearance FOV exceeds scan processing FOV'
            )

        # ============================================================
        # INTERNAL STATE
        # ============================================================

        self.current_speed = 0.0

        self.last_scan_time = None

        self.last_odom_time = None

        self.last_motor_state_time = None

        self.motor_state = 'DISARMED'

        self.motion_enabled = False

        self.scan_valid = False

        self.odom_valid = False

        self.latest_steering = 0.0

        self.filtered_steering = 0.0

        self.latest_clearance = 0.0

        self.gap_available = False

        self.previous_health = None

        # ============================================================
        # SUBSCRIBERS
        # ============================================================

        self.scan_sub = self.create_subscription(

            LaserScan,

            self.scan_topic,

            self.scan_callback,

            qos_profile_sensor_data
        )

        self.odom_sub = self.create_subscription(

            Odometry,

            self.odom_topic,

            self.odom_callback,

            qos_profile_sensor_data
        )

        self.motor_state_sub = self.create_subscription(

            String,

            self.motor_state_topic,

            self.motor_state_callback,

            1
        )

        # ============================================================
        # PUBLISHERS
        # ============================================================

        self.drive_pub = self.create_publisher(

            AckermannDriveStamped,

            self.drive_topic,

            1
        )

        self.brake_pub = self.create_publisher(

            Float64,

            self.brake_request_topic,

            1
        )

        self.target_speed_pub = self.create_publisher(

            Float64,

            self.target_speed_topic,

            1
        )

        self.target_angle_pub = self.create_publisher(

            Float64,

            self.target_angle_topic,

            1
        )

        self.clearance_pub = self.create_publisher(

            Float64,

            self.clearance_topic,

            1
        )

        # ============================================================
        # CONTROL LOOP
        # ============================================================

        self.steady_clock = Clock(

            clock_type=ClockType.STEADY_TIME
        )

        self.timer = self.create_timer(

            1.0 / self.control_rate,

            self.control_loop,

            clock=self.steady_clock
        )

        self.get_logger().info(
            'Follow the Gap V1 started'
        )

        self.get_logger().info(

            f'Maximum speed: '

            f'{self.maximum_speed:.2f} m/s'
        )

        self.get_logger().info(

            f'Active braking: '

            f'{self.enable_active_braking}'
        )

    # ================================================================
    # GENERAL CLAMP
    # ================================================================

    def clamp(self, value, minimum, maximum):

        return max(

            minimum,

            min(value, maximum)
        )

    # ================================================================
    # WATCHDOG
    # ================================================================

    def is_fresh(self, timestamp, timeout):

        if timestamp is None:

            return False

        age = time.monotonic() - timestamp

        return (

            0.0 <= age <= timeout
        )

    # ================================================================
    # ODOMETRY CALLBACK
    # ================================================================

    def odom_callback(self, msg):

        vx = float(

            msg.twist.twist.linear.x
        )

        if not math.isfinite(vx):

            self.odom_valid = False

            self.last_odom_time = None

            return

        self.current_speed = abs(vx)

        self.last_odom_time = time.monotonic()

        self.odom_valid = True

    # ================================================================
    # MOTOR ARBITER STATE
    # ================================================================

    def motor_state_callback(self, msg):

        if not self.is_fresh(

            self.last_motor_state_time,

            self.motor_state_timeout
        ):

            self.motion_enabled = False

        self.motor_state = msg.data

        self.last_motor_state_time = (

            time.monotonic()
        )

        # Wait for DRIVE before producing nonzero
        # autonomous speed commands.
        #
        # Once driving is enabled, BRAKE is also a valid
        # operating state during normal active deceleration.

        if self.motor_state == 'DRIVE':

            self.motion_enabled = True

        elif self.motor_state == 'BRAKE':

            pass

        else:

            self.motion_enabled = False

    # ================================================================
    # LIDAR PREPROCESSING
    # ================================================================

    def preprocess_scan(self, scan):

        if (

            len(scan.ranges) == 0

            or not math.isfinite(scan.angle_min)

            or not math.isfinite(scan.angle_increment)

            or scan.angle_increment == 0.0

            or not math.isfinite(scan.range_min)

            or not math.isfinite(scan.range_max)

            or scan.range_max <= scan.range_min
        ):

            return None, None

        half_fov = math.radians(

            self.front_fov_degrees / 2.0
        )

        minimum_range = max(

            scan.range_min,

            self.minimum_valid_range
        )

        maximum_range = min(

            scan.range_max,

            self.maximum_lidar_range
        )

        angles = []

        ranges = []

        valid_beams = 0

        for index, raw_distance in enumerate(scan.ranges):

            angle = (

                scan.angle_min

                + index * scan.angle_increment
            )

            if abs(angle) > half_fov:

                continue

            distance = float(raw_distance)

            angles.append(angle)

            # Invalid measurements are not treated as
            # proven traversable space.

            if (

                not math.isfinite(distance)

                or distance < minimum_range

                or distance > scan.range_max
            ):

                ranges.append(0.0)

                continue

            ranges.append(

                min(distance, maximum_range)
            )

            valid_beams += 1

        if len(ranges) == 0:

            return None, None

        valid_fraction = (

            valid_beams / len(ranges)
        )

        if (

            valid_fraction
            < self.minimum_valid_beam_fraction
        ):

            return None, None

        return angles, ranges

    # ================================================================
    # CLOSEST OBSTACLE
    # ================================================================

    def find_closest_obstacle(self, ranges):

        valid_indices = [

            index

            for index, distance in enumerate(ranges)

            if distance > 0.0
        ]

        if not valid_indices:

            return None

        return min(

            valid_indices,

            key=lambda index: ranges[index]
        )

    # ================================================================
    # SAFETY BUBBLE
    # ================================================================

    def apply_safety_bubble(

        self,

        angles,

        ranges,

        closest_index

    ):

        if closest_index is None:

            return

        closest_distance = ranges[closest_index]

        closest_angle = angles[closest_index]

        if closest_distance <= self.safety_bubble_radius:

            # Extremely close obstacle. No proven safe gap.

            for index in range(len(ranges)):

                ranges[index] = 0.0

            return

        ratio = self.clamp(

            self.safety_bubble_radius
            / closest_distance,

            0.0,

            1.0
        )

        bubble_half_angle = math.asin(ratio)

        for index, angle in enumerate(angles):

            if (

                abs(angle - closest_angle)

                <= bubble_half_angle
            ):

                ranges[index] = 0.0

    # ================================================================
    # FIND LARGEST AVAILABLE GAP
    # ================================================================

    def find_largest_gap(self, angles, ranges):

        minimum_width = math.radians(

            self.minimum_gap_width_degrees
        )

        best_gap = None

        best_width = -1.0

        best_clearance = -1.0

        index = 0

        count = len(ranges)

        while index < count:

            if ranges[index] < self.minimum_gap_distance:

                index += 1

                continue

            start = index

            while (

                index < count

                and ranges[index]
                    >= self.minimum_gap_distance
            ):

                index += 1

            end = index - 1

            width = abs(

                angles[end] - angles[start]
            )

            if width < minimum_width:

                continue

            clearance = (

                sum(ranges[start:end + 1])

                / (end - start + 1)
            )

            if (

                width > best_width

                or (

                    abs(width - best_width) < 1e-6

                    and clearance > best_clearance
                )
            ):

                best_gap = (start, end)

                best_width = width

                best_clearance = clearance

        return best_gap

    # ================================================================
    # CHOOSE TARGET INSIDE GAP
    # ================================================================

    def choose_target(self, angles, ranges, gap):

        start, end = gap

        midpoint = (

            start + end
        ) // 2

        half_window = math.radians(

            self.target_window_degrees / 2.0
        )

        center_angle = angles[midpoint]

        weighted_angle = 0.0

        total_weight = 0.0

        for index in range(start, end + 1):

            if (

                abs(angles[index] - center_angle)

                > half_window
            ):

                continue

            weight = ranges[index]

            weighted_angle += (

                angles[index] * weight
            )

            total_weight += weight

        if total_weight <= 0.0:

            return center_angle

        return (

            weighted_angle / total_weight
        )

    # ================================================================
    # FORWARD CLEARANCE
    # ================================================================

    def calculate_clearance(

        self,

        angles,

        original_ranges,

        target_angle

    ):

        half_fov = math.radians(

            self.forward_clearance_fov_degrees / 2.0
        )

        forward_ranges = [

            distance

            for angle, distance in zip(

                angles,

                original_ranges
            )

            if abs(angle) <= half_fov
        ]

        target_ranges = [

            distance

            for angle, distance in zip(

                angles,

                original_ranges
            )

            if abs(angle - target_angle) <= half_fov
        ]

        if not forward_ranges or not target_ranges:

            return 0.0

        # Use the more conservative clearance from
        # the forward sector and selected direction.

        return min(

            min(forward_ranges),

            min(target_ranges)
        )

    # ================================================================
    # LASER SCAN CALLBACK
    # ================================================================

    def scan_callback(self, scan):

        angles, ranges = self.preprocess_scan(scan)

        if angles is None or ranges is None:

            self.scan_valid = False

            self.gap_available = False

            self.last_scan_time = None

            return

        self.scan_valid = True

        self.last_scan_time = time.monotonic()

        original_ranges = ranges.copy()

        # ------------------------------------------------------------
        # SAFETY BUBBLE
        # ------------------------------------------------------------

        closest_index = self.find_closest_obstacle(

            ranges
        )

        self.apply_safety_bubble(

            angles,

            ranges,

            closest_index
        )

        # ------------------------------------------------------------
        # GAP SELECTION
        # ------------------------------------------------------------

        gap = self.find_largest_gap(

            angles,

            ranges
        )

        if gap is None:

            self.gap_available = False

            self.latest_clearance = 0.0

            self.latest_steering = 0.0

            self.filtered_steering = 0.0

            return

        self.gap_available = True

        # ------------------------------------------------------------
        # TARGET SELECTION
        # ------------------------------------------------------------

        target_angle = self.choose_target(

            angles,

            ranges,

            gap
        )

        # ------------------------------------------------------------
        # STEERING LIMIT
        # ------------------------------------------------------------

        steering = (

            target_angle

            * self.steering_gain
        )

        steering = self.clamp(

            steering,

            -self.maximum_steering_angle,

            self.maximum_steering_angle
        )

        # ------------------------------------------------------------
        # STEERING SMOOTHING
        # ------------------------------------------------------------

        alpha = self.steering_filter_alpha

        self.filtered_steering = (

            alpha

            * steering

            + (1.0 - alpha)

            * self.filtered_steering
        )

        self.latest_steering = (

            self.filtered_steering
        )

        # ------------------------------------------------------------
        # CLEARANCE MEASUREMENT
        # ------------------------------------------------------------

        self.latest_clearance = self.calculate_clearance(

            angles,

            original_ranges,

            target_angle
        )

    # ================================================================
    # STEERING-BASED SPEED LIMIT
    # ================================================================

    def calculate_corner_speed(self, steering):

        steering_fraction = self.clamp(

            abs(steering)
            / self.maximum_steering_angle,

            0.0,

            1.0
        )

        reduction = (

            steering_fraction
            ** self.corner_speed_exponent
        )

        speed = (

            self.maximum_speed

            - reduction

            * (

                self.maximum_speed

                - self.corner_speed
            )
        )

        return self.clamp(

            speed,

            self.corner_speed,

            self.maximum_speed
        )

    # ================================================================
    # CLEARANCE-BASED SPEED LIMIT
    # ================================================================

    def calculate_clearance_speed(self, clearance):

        usable_distance = max(

            0.0,

            clearance - self.stopping_clearance
        )

        speed = math.sqrt(

            2.0

            * self.clearance_deceleration

            * usable_distance
        )

        return self.clamp(

            speed,

            0.0,

            self.maximum_speed
        )

    # ================================================================
    # FINAL TARGET SPEED
    # ================================================================

    def calculate_target_speed(self):

        if not self.gap_available:

            return 0.0

        steering_speed = self.calculate_corner_speed(

            self.latest_steering
        )

        clearance_speed = self.calculate_clearance_speed(

            self.latest_clearance
        )

        target_speed = min(

            steering_speed,

            clearance_speed,

            self.maximum_speed
        )

        # Do not raise an unsafe small speed request to
        # the minimum moving speed.
        #
        # If clearance requires a speed below the motor's
        # minimum reliable movement speed, command zero.

        if target_speed < self.minimum_command_speed:

            return 0.0

        return target_speed

    # ================================================================
    # ACTIVE DECELERATION REQUEST
    # ================================================================

    def calculate_braking_request(self, target_speed):

        if not self.enable_active_braking:

            return 0.0

        speed_error = (

            self.current_speed

            - target_speed
        )

        if (

            speed_error

            <= self.speed_error_deadband
        ):

            return 0.0

        requested_deceleration = (

            self.braking_gain

            * speed_error
        )

        return self.clamp(

            requested_deceleration,

            0.0,

            self.maximum_deceleration
        )

    # ================================================================
    # PUBLISH DRIVE REQUEST
    # ================================================================

    def publish_drive(self, speed, steering):

        msg = AckermannDriveStamped()

        msg.header.stamp = (

            self.get_clock().now().to_msg()
        )

        msg.header.frame_id = 'base_link'

        msg.drive.speed = float(speed)

        msg.drive.steering_angle = float(steering)

        self.drive_pub.publish(msg)

    # ================================================================
    # PUBLISH DECELERATION REQUEST
    # ================================================================

    def publish_brake(self, deceleration):

        msg = Float64()

        msg.data = float(deceleration)

        self.brake_pub.publish(msg)

    # ================================================================
    # PUBLISH DIAGNOSTICS
    # ================================================================

    def publish_diagnostics(

        self,

        target_speed,

        steering

    ):

        speed_msg = Float64()

        speed_msg.data = float(target_speed)

        self.target_speed_pub.publish(speed_msg)

        steering_msg = Float64()

        steering_msg.data = float(steering)

        self.target_angle_pub.publish(steering_msg)

        clearance_msg = Float64()

        clearance_msg.data = float(

            self.latest_clearance
        )

        self.clearance_pub.publish(clearance_msg)

    # ================================================================
    # SENSOR HEALTH
    # ================================================================

    def inputs_are_healthy(self):

        return (

            self.scan_valid

            and self.odom_valid

            and self.is_fresh(

                self.last_scan_time,

                self.scan_timeout
            )

            and self.is_fresh(

                self.last_odom_time,

                self.odom_timeout
            )

            and self.is_fresh(

                self.last_motor_state_time,

                self.motor_state_timeout
            )
        )

    # ================================================================
    # MAIN CONTROL LOOP
    # ================================================================

    def control_loop(self):

        healthy = self.inputs_are_healthy()

        if healthy != self.previous_health:

            if healthy:

                self.get_logger().info(

                    'Follow the Gap inputs healthy'
                )

            else:

                self.get_logger().warn(

                    'Follow the Gap inputs unavailable'
                )

            self.previous_health = healthy

        # ------------------------------------------------------------
        # SENSOR WATCHDOG
        # ------------------------------------------------------------
        #
        # Stop refreshing autonomous drive commands on a
        # critical input failure.
        #
        # In the isolated autonomous mux configuration,
        # motor_arbiter must detect the raw speed timeout.
        #

        if not healthy:

            self.motion_enabled = False

            self.filtered_steering = 0.0

            return

        # ------------------------------------------------------------
        # AUTONOMOUS ARMING
        # ------------------------------------------------------------

        if not self.motion_enabled:

            self.filtered_steering = 0.0

            self.publish_drive(

                0.0,

                0.0
            )

            self.publish_brake(0.0)

            self.publish_diagnostics(

                0.0,

                0.0
            )

            return

        # ------------------------------------------------------------
        # NORMAL AUTONOMOUS DRIVING
        # ------------------------------------------------------------

        steering = self.latest_steering

        target_speed = self.calculate_target_speed()

        brake_request = self.calculate_braking_request(

            target_speed
        )

        # Publish desired physical deceleration.
        # The brake controller determines motor current.

        self.publish_brake(brake_request)

        # Continue refreshing the appropriate target speed.
        # Motor arbiter prevents speed packets from reaching
        # the VESC whenever active braking takes priority.

        self.publish_drive(

            target_speed,

            steering
        )

        self.publish_diagnostics(

            target_speed,

            steering
        )


def main(args=None):

    rclpy.init(args=args)

    node = FollowTheGap()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        node.destroy_node()

        rclpy.shutdown()


if __name__ == '__main__':

    main()