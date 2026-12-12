#!/usr/bin/env python3

from dataclasses import fields
import json
import math
import os
import time

import rclpy

from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64, Bool, String, UInt64MultiArray

from .stopping_guard import SweepConfig, evaluate


class TTCSafety(Node):

    """
    F1TENTH TTC Safety V2.

    Responsibilities:
        - Calculate forward time to collision.
        - Detect dangerously close obstacles.
        - Request direct emergency motor brake current.
        - Maintain a 100 Hz brake request heartbeat.
        - Supervise LiDAR and odometry freshness.
        - Apply minimum brake hold time.
        - Require consecutive clear scans before release.
        - Require deadman release following a TTC intervention.

    This node does not directly communicate with the VESC.

    Emergency current is arbitrated downstream by:
        brake_request_arbiter
        motor_arbiter
    """

    def __init__(self):

        super().__init__('ttc_safety')

        # ============================================================
        # PARAMETERS
        # ============================================================

        defaults = {
            'supervised_manual_reverse': False,

            # INPUT TOPICS

            'scan_topic': '/scan',

            'odom_topic': '/odom',

            'drive_permission_topic':
                '/safety/drive_permitted',

            # OUTPUT TOPICS

            'brake_request_topic':
                '/brake/ttc/current',

            'ttc_diagnostic_topic':
                '/ttc/min_ttc',

            'active_topic':
                '/ttc/active',

            'state_topic':
                '/ttc/state',

            # FIELD OF VIEW

            'front_fov_degrees': 30.0,

            # TTC SETTINGS

            'ttc_engage_threshold': 1.0,

            'ttc_release_threshold': 2.0,

            'minimum_vehicle_speed': 0.10,

            'minimum_valid_range': 0.05,

            'minimum_dangerous_beams': 3,

            'minimum_valid_beam_fraction': 0.50,

            # DISTANCE SETTINGS

            'hard_stop_distance': 0.15,

            'release_distance': 1.0,

            # LATCH SETTINGS

            'clear_scans_required': 5,

            'minimum_brake_hold_time': 0.50,

            # EMERGENCY BRAKING CURRENT

            'emergency_brake_current': 30.0,

            # WATCHDOGS

            'scan_timeout': 0.20,

            'odom_timeout': 0.20,

            'permission_timeout': 0.15,

            # CONTROL FREQUENCY

            'control_rate': 100.0,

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

            'ttc_engage_threshold',

            'ttc_release_threshold',

            'minimum_valid_range',

            'hard_stop_distance',

            'release_distance',

            'emergency_brake_current',

            'scan_timeout',

            'odom_timeout',

            'permission_timeout',

            'control_rate',

        ]:

            value = getattr(self, name)

            if not math.isfinite(value) or value <= 0.0:

                raise ValueError(
                    f'Invalid parameter: {name}'
                )

        if not (

            0.0 < self.front_fov_degrees <= 180.0
        ):

            raise ValueError('Invalid front FOV')

        if not (

            self.ttc_release_threshold
            > self.ttc_engage_threshold
        ):

            raise ValueError(
                'TTC release threshold must exceed engage threshold'
            )

        if self.release_distance <= self.hard_stop_distance:

            raise ValueError('Invalid release distance')

        if self.emergency_brake_current > 60.0:

            raise ValueError(
                'Emergency current exceeds global 60 A ceiling'
            )

        if self.minimum_dangerous_beams < 1:

            raise ValueError('Invalid dangerous beam count')

        if self.clear_scans_required < 1:

            raise ValueError('Invalid clear scan count')

        if not (

            0.0 < self.minimum_valid_beam_fraction <= 1.0
        ):

            raise ValueError('Invalid valid beam fraction')

        for name in [

            'minimum_vehicle_speed',

            'minimum_brake_hold_time',

        ]:

            value = getattr(self, name)

            if not math.isfinite(value) or value < 0.0:

                raise ValueError(
                    f'Invalid parameter: {name}'
                )

        self.front_fov_radians = math.radians(

            self.front_fov_degrees
        )

        # ============================================================
        # INTERNAL STATE
        # ============================================================

        self.current_longitudinal_speed = 0.0

        self.last_scan_time = None

        self.last_odom_time = None

        self.last_permission_time = None

        self.drive_permitted = False

        self.reverse_context = None
        self.reverse_context_time = None
        self.checked_context = None
        if self.supervised_manual_reverse:
            self.create_subscription(
                UInt64MultiArray, '/drive_mode/reverse_context', self.on_reverse_context, 1
            )
            self.context_ack_pub = self.create_publisher(
                UInt64MultiArray, '/ttc/reverse_context_ack', 1
            )

        self.configure_v3()

        self.scan_valid = False

        self.odom_valid = False

        self.safety_active = False

        self.safety_activation_time = None

        self.deadman_release_seen = False

        self.clear_scan_count = 0

        self.minimum_ttc = float('inf')

        self.minimum_front_range = float('inf')

        self.previous_state = None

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

        self.permission_sub = self.create_subscription(

            Bool,

            self.drive_permission_topic,

            self.permission_callback,

            1
        )

        # ============================================================
        # PUBLISHERS
        # ============================================================

        self.brake_pub = self.create_publisher(

            Float64,

            self.brake_request_topic,

            1
        )

        self.ttc_pub = self.create_publisher(

            Float64,

            self.ttc_diagnostic_topic,

            1
        )

        self.active_pub = self.create_publisher(

            Bool,

            self.active_topic,

            1
        )

        self.state_pub = self.create_publisher(

            String,

            self.state_topic,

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
            'TTC Safety V2 started'
        )

        self.get_logger().info(

            f'Emergency brake: '

            f'{self.emergency_brake_current:.1f} A'
        )

    # ================================================================
    # WATCHDOG HELPER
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

        if self.v3_config:
            self.v3_odom_seen = True

        vx = float(

            msg.twist.twist.linear.x
        )

        if not math.isfinite(vx):

            self.odom_valid = False

            self.last_odom_time = None

            return

        self.current_longitudinal_speed = vx

        self.last_odom_time = time.monotonic()

        self.odom_valid = True

    # ================================================================
    # DRIVE PERMISSION CALLBACK
    # ================================================================

    def permission_callback(self, msg):

        self.drive_permitted = bool(msg.data)

        self.last_permission_time = time.monotonic()

        if self.safety_active:

            if not self.drive_permitted:

                self.deadman_release_seen = True

    # ================================================================
    # SENSOR HEALTH
    # ================================================================

    def sensors_are_healthy(self):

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
        )

    # ================================================================
    # ACTIVATE SAFETY
    # ================================================================

    def activate_safety(self, reason):

        if self.safety_active:

            return

        self.safety_active = True

        self.safety_activation_time = (

            time.monotonic()
        )

        self.clear_scan_count = 0

        self.deadman_release_seen = False

        self.get_logger().warn(

            f'TTC ACTIVE: {reason}'
        )

    # ================================================================
    # RELEASE SAFETY
    # ================================================================

    def release_safety(self):

        self.safety_active = False

        self.safety_activation_time = None

        self.clear_scan_count = 0

        self.deadman_release_seen = False

        self.get_logger().info(

            'TTC RELEASED — clear travel direction and deadman released'
        )

    # ================================================================
    # MINIMUM HOLD TIME
    # ================================================================

    def minimum_hold_complete(self):

        if self.safety_activation_time is None:

            return False

        elapsed = (

            time.monotonic()

            - self.safety_activation_time
        )

        return (

            elapsed >= self.minimum_brake_hold_time
        )

    # ================================================================
    # LASER SCAN CALLBACK
    # ================================================================

    def configure_v3(self):
        profile = self.declare_parameter('stopping_guard_profile', 'legacy').value
        self.v3_config = None
        if profile == 'legacy':
            return
        if (
            profile != 'simulation' or not self.supervised_manual_reverse
            or os.environ.get('F1TENTH_SOFTWARE_TEST') != '1'
            or os.environ.get('ROS_LOCALHOST_ONLY') != '1'
            or not os.environ.get('ROS_DOMAIN_ID', '').isdigit()
            or int(os.environ['ROS_DOMAIN_ID']) <= 0
        ):
            raise ValueError('V3 is supported only in the isolated hardware-disabled simulation profile')
        self.v3_config = SweepConfig(**{
            field.name: self.declare_parameter(field.name, float('nan')).value
            for field in fields(SweepConfig)
        })
        self.v3_scan_seen = self.v3_odom_seen = False
        self.v3_intent = self.v3_intent_time = None
        self.v3_steering = self.v3_steering_time = None
        self.v3_result = self.v3_checked = self.v3_checked_time = None
        self.v3_triggers = []
        self.v3_latched_reason = None
        self.v3_diagnostics = self.create_publisher(String, '/ttc/v3/diagnostics', 1)
        self.v3_envelope = self.create_publisher(String, '/ttc/forward_envelope', 1)
        self.create_subscription(String, '/drive_mode/forward_intent', self.on_v3_intent, 1)
        self.create_subscription(
            Float64, '/sensors/servo_position_command', self.on_v3_steering, 1
        )

    def on_v3_intent(self, message):
        self.v3_intent = None
        try:
            key, speed, angle = json.loads(message.data)
            if (
                not isinstance(key, list) or len(key) != 4
                or not all(type(field) is int and field >= 0 for field in key)
                or not math.isfinite(speed) or speed < 0
                or not math.isfinite(angle)
            ):
                return
        except (ValueError, TypeError, OverflowError):
            return
        self.v3_intent = (key, speed, angle)
        self.v3_intent_time = time.monotonic()

    def on_v3_steering(self, message):
        config = self.v3_config
        angle = (message.data - config.servo_center) / config.servo_per_steering_rad
        self.v3_steering = (
            angle if math.isfinite(angle) and abs(angle) <= config.maximum_steering_rad else None
        )
        self.v3_steering_time = time.monotonic()

    def v3_input_fault(self):
        if (
            self.v3_steering is None
            or not self.is_fresh(self.v3_steering_time, self.permission_timeout)
        ):
            return 'INVALID_STEERING_INFORMATION'
        if (
            self.v3_intent is None or not self.context_is_fresh()
            or self.v3_intent[0][:3] != list(self.reverse_context)
            or not self.is_fresh(self.v3_intent_time, self.permission_timeout)
        ):
            return 'FORWARD_INTENT_UNAVAILABLE'
        if abs(self.v3_intent[2]) > self.v3_config.maximum_steering_rad:
            return 'INVALID_STEERING_INFORMATION'
        return None

    def evaluate_v3_scan(self, scan):
        self.v3_result = self.v3_checked = None
        if not self.v3_input_fault() and scan.header.frame_id == 'laser':
            self.v3_result = evaluate(
                self.v3_config, scan, self.current_longitudinal_speed,
                self.v3_intent[1], self.v3_steering, self.v3_intent[2],
            )
            self.v3_checked = (*self.v3_intent, self.v3_steering)
            self.v3_checked_time = self.last_scan_time

    def v3_health_fault(self):
        if not self.scan_valid:
            return 'INVALID_SCAN' if self.v3_scan_seen else 'STALE_SCAN'
        if not self.is_fresh(self.last_scan_time, self.scan_timeout):
            return 'STALE_SCAN'
        if not self.odom_valid:
            return 'INVALID_ODOMETRY' if self.v3_odom_seen else 'STALE_ODOMETRY'
        if not self.is_fresh(self.last_odom_time, self.odom_timeout):
            return 'STALE_ODOMETRY'
        if not self.is_fresh(self.last_permission_time, self.permission_timeout):
            return 'PERMISSION_FAULT'
        if self.supervised_reverse_active():
            return None
        input_fault = self.v3_input_fault()
        if input_fault:
            return input_fault
        if (
            self.v3_result is None or self.v3_checked[0][:3] != list(self.reverse_context)
            or not self.v3_result.coverage
        ):
            return 'INSUFFICIENT_FOOTPRINT_COVERAGE'
        return None

    def publish_v3_status(self, fault, reverse):
        result = self.v3_result
        valid_geometry = result is not None and not reverse and self.v3_checked is not None
        self.v3_diagnostics.publish(String(data=json.dumps({
            'health_fault': fault,
            'triggers': self.v3_triggers,
            'braking_reason': self.v3_latched_reason if self.safety_active else None,
            'manual_reverse_exemption': reverse,
            'measured_speed_mps': self.current_longitudinal_speed if self.odom_valid else None,
            'commanded_speed_mps': self.v3_intent[1] if self.v3_intent else None,
            'minimum_ttc_s': self.minimum_ttc if math.isfinite(self.minimum_ttc) else None,
            'required_stopping_distance_m': result.required if valid_geometry else None,
            'available_clearance_m': result.clearance if valid_geometry else None,
            'clearance_lower_bound_m': (
                result.horizon if valid_geometry and result.coverage and result.clearance is None
                else None
            ),
            'footprint_coverage': result.coverage if valid_geometry else None,
        })))
        approval = None
        if (
            not fault and not reverse and not self.safety_active and self.v3_checked is not None
            and self.v3_checked[0] == self.v3_intent[0]
            and self.is_fresh(self.v3_checked_time,
                              min(self.scan_timeout, self.v3_config.reaction_latency_s))
            and abs(self.v3_checked[3] - self.v3_steering)
                <= self.v3_config.steering_uncertainty_rad
            and self.current_longitudinal_speed <= (
                result.speed_bound
                + self.v3_config.reaction_acceleration_mps2 * self.v3_config.reaction_latency_s
            )
        ):
            approval = self.v3_checked[:3]
        self.v3_envelope.publish(String(data=json.dumps(approval)))

    def on_reverse_context(self, msg):
        if len(msg.data) != 3 or not msg.data[0] or not msg.data[1] or msg.data[2] not in (0, 1):
            return
        context = tuple(msg.data)
        if self.reverse_context != context:
            self.checked_context = None
            self.clear_scan_count = 0
            if self.v3_config:
                self.v3_result = self.v3_checked = None
        self.reverse_context = context
        self.reverse_context_time = time.monotonic()

    def context_is_fresh(self):
        return self.is_fresh(self.reverse_context_time, self.permission_timeout)

    def supervised_reverse_active(self):
        return (
            self.supervised_manual_reverse and self.context_is_fresh()
            and self.reverse_context[2] == 1 and self.odom_valid
            and self.is_fresh(self.last_odom_time, self.odom_timeout)
            and self.current_longitudinal_speed <= 0.05
        )

    def scan_callback(self, scan):
        self.checked_context = None
        if self.v3_config:
            self.v3_scan_seen = True
            self.v3_result = self.v3_checked = None
            self.v3_triggers = []

        # ============================================================
        # VALIDATE SCAN METADATA
        # ============================================================

        if (

            len(scan.ranges) == 0

            or not math.isfinite(scan.angle_min)

            or not math.isfinite(scan.angle_increment)

            or scan.angle_increment == 0.0

            or not math.isfinite(scan.range_min)

            or not math.isfinite(scan.range_max)

            or scan.range_max <= scan.range_min
        ):

            self.scan_valid = False

            self.clear_scan_count = 0

            return

        # ============================================================
        # SCAN VARIABLES
        # ============================================================

        minimum_ttc = float('inf')

        minimum_front_range = float('inf')

        dangerous_beams = 0

        total_front_beams = 0

        valid_front_beams = 0

        hard_stop_detected = False

        half_fov = (

            self.front_fov_radians / 2.0
        )

        angle = scan.angle_min

        forward_speed = max(

            0.0,

            self.current_longitudinal_speed
        )

        effective_min_range = max(

            scan.range_min,

            self.minimum_valid_range
        )

        # ============================================================
        # PROCESS FRONT LIDAR BEAMS
        # ============================================================

        for raw_distance in scan.ranges:

            beam_angle = angle

            angle += scan.angle_increment

            if abs(beam_angle) > half_fov:

                continue

            total_front_beams += 1

            distance = float(raw_distance)

            # Reject NaN, infinity and invalid ranges.
            # Unknown measurements are not proven clearance.

            if not math.isfinite(distance):

                continue

            if (

                distance < effective_min_range

                or distance > scan.range_max
            ):

                continue

            valid_front_beams += 1

            minimum_front_range = min(

                minimum_front_range,

                distance
            )

            # --------------------------------------------------------
            # PHYSICAL HARD STOP DISTANCE
            # --------------------------------------------------------

            if distance <= self.hard_stop_distance:

                hard_stop_detected = True

            # --------------------------------------------------------
            # TIME TO COLLISION
            # --------------------------------------------------------

            if (

                forward_speed
                < self.minimum_vehicle_speed

                or forward_speed <= 0.0
            ):

                continue

            closing_velocity = (

                forward_speed

                * math.cos(beam_angle)
            )

            if closing_velocity <= 0.0:

                continue

            ttc = distance / closing_velocity

            minimum_ttc = min(

                minimum_ttc,

                ttc
            )

            if ttc <= self.ttc_engage_threshold:

                dangerous_beams += 1

        # ============================================================
        # VALIDATE FRONT SCAN COVERAGE
        # ============================================================

        if total_front_beams == 0:

            self.scan_valid = False

            self.clear_scan_count = 0

            return

        valid_fraction = (

            valid_front_beams

            / total_front_beams
        )

        self.scan_valid = (

            valid_front_beams > 0

            and valid_fraction
                >= self.minimum_valid_beam_fraction
        )

        if not self.scan_valid:

            self.clear_scan_count = 0

            return

        self.last_scan_time = time.monotonic()

        self.minimum_ttc = minimum_ttc

        self.minimum_front_range = minimum_front_range

        # ============================================================
        # CHECK ODOMETRY BEFORE USING TTC
        # ============================================================

        if (

            not self.odom_valid

            or not self.is_fresh(

                self.last_odom_time,

                self.odom_timeout
            )
        ):

            self.clear_scan_count = 0

            return

        reverse_recovery = self.supervised_reverse_active()
        if self.context_is_fresh() and bool(self.reverse_context[2]) == reverse_recovery:
            self.checked_context = self.reverse_context

        if self.v3_config and not reverse_recovery:
            self.evaluate_v3_scan(scan)
            if self.v3_result and self.v3_result.trigger:
                self.v3_triggers.append(self.v3_result.trigger)
            if hard_stop_detected:
                self.v3_triggers.append('LEGACY_HARD_STOP')
            if dangerous_beams >= self.minimum_dangerous_beams and minimum_ttc <= self.ttc_engage_threshold:
                self.v3_triggers.append('CONVENTIONAL_TTC')
            if self.v3_triggers:
                if not self.safety_active:
                    self.v3_latched_reason = self.v3_triggers[0]
                self.activate_safety(','.join(self.v3_triggers))
                self.clear_scan_count = 0
                self.control_loop()
                return

        # ============================================================
        # IMMEDIATE HARD STOP
        # ============================================================

        if hard_stop_detected and not reverse_recovery:

            self.activate_safety(

                'Obstacle inside hard-stop distance'
            )

            self.clear_scan_count = 0

            self.control_loop()

            return

        # ============================================================
        # TTC EMERGENCY ENGAGEMENT
        # ============================================================

        if (

            not reverse_recovery
            and dangerous_beams >= self.minimum_dangerous_beams

            and minimum_ttc
                <= self.ttc_engage_threshold
        ):

            self.activate_safety(

                f'Minimum TTC={minimum_ttc:.3f}s'
            )

            self.clear_scan_count = 0

            self.control_loop()

            return

        # ============================================================
        # LATCHED SAFETY RELEASE
        # ============================================================

        if self.safety_active:

            ttc_is_safe = (

                minimum_ttc
                >= self.ttc_release_threshold
            )

            front_is_clear = (

                minimum_front_range
                >= self.release_distance
            )

            clear_scan = (

                self.minimum_hold_complete()

                and (reverse_recovery or (
                    ttc_is_safe and front_is_clear
                    and (not self.v3_config or self.v3_health_fault() is None)
                ))
            )

            if clear_scan:

                self.clear_scan_count += 1

            else:

                self.clear_scan_count = 0

            # Require L1 to be released at the time of
            # clearing the TTC latch. This prevents an
            # automatic launch when an obstacle moves away.

            deadman_released = (

                self.deadman_release_seen

                and not self.drive_permitted

                and self.is_fresh(

                    self.last_permission_time,

                    self.permission_timeout
                )
            )

            if (

                self.clear_scan_count
                    >= self.clear_scans_required

                and deadman_released
            ):

                self.release_safety()

        self.control_loop()

    # ================================================================
    # PUBLISH DIAGNOSTICS
    # ================================================================

    def publish_diagnostics(self, state, active):

        ttc_msg = Float64()

        if math.isfinite(self.minimum_ttc):

            ttc_msg.data = float(self.minimum_ttc)

        else:

            ttc_msg.data = -1.0

        self.ttc_pub.publish(ttc_msg)

        active_msg = Bool()

        active_msg.data = bool(active)

        self.active_pub.publish(active_msg)

        state_msg = String()

        state_msg.data = state

        self.state_pub.publish(state_msg)

        if state != self.previous_state:

            self.get_logger().info(

                f'TTC state: {state}'
            )

            self.previous_state = state

    # ================================================================
    # MAIN CONTROL LOOP — 100 HZ
    # ================================================================

    def control_loop(self):

        # ============================================================
        # SENSOR WATCHDOG
        # ============================================================
        #
        # Do not publish a healthy zero-current heartbeat
        # when sensor data is missing or invalid.
        #
        # Stop publishing brake requests so that
        # brake_request_arbiter detects the missing required
        # source and motor_arbiter executes fault braking.
        #

        v3_fault = self.v3_health_fault() if self.v3_config else None
        if self.v3_config:
            self.publish_v3_status(v3_fault, self.supervised_reverse_active())

        permission_fresh = self.is_fresh(

            self.last_permission_time,

            self.permission_timeout
        )

        if (

            not self.sensors_are_healthy()

            or not permission_fresh
        ):

            self.clear_scan_count = 0

            self.minimum_ttc = float('inf')

            self.publish_diagnostics(

                'SENSOR_OR_PERMISSION_FAULT',

                True
            )

            return

        if v3_fault and not (
            v3_fault == 'INSUFFICIENT_FOOTPRINT_COVERAGE' and self.safety_active
            and self.v3_triggers
        ):
            self.clear_scan_count = 0
            self.publish_diagnostics(v3_fault, True)
            return

        # ============================================================
        # BRAKE CURRENT HEARTBEAT
        # ============================================================

        brake_msg = Float64()

        if self.safety_active:

            brake_msg.data = float(

                self.emergency_brake_current
            )

            self.publish_diagnostics(

                'EMERGENCY_BRAKING',

                True
            )

        else:

            brake_msg.data = 0.0

            self.publish_diagnostics(

                'MANUAL_REVERSE_NO_REAR_TTC' if self.supervised_reverse_active() else 'CLEAR',

                False
            )

        self.brake_pub.publish(brake_msg)
        if (
            self.supervised_manual_reverse and not self.safety_active
            and self.checked_context is not None and self.context_is_fresh()
            and self.checked_context == self.reverse_context
            and bool(self.checked_context[2]) == self.supervised_reverse_active()
        ):
            self.context_ack_pub.publish(UInt64MultiArray(data=self.checked_context))


def main(args=None):

    rclpy.init(args=args)

    node = TTCSafety()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        node.destroy_node()

        rclpy.shutdown()


if __name__ == '__main__':

    main()