#!/usr/bin/env python3

import math
import time

import rclpy

from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import QoSProfile

from std_msgs.msg import Float64, Bool, String, UInt64MultiArray
from std_srvs.srv import Trigger


class MotorArbiter(Node):
    """
    F1TENTH Motor Arbiter V2.1.

    Final authority over VESC propulsion and braking.

    Operating states:
        DISARMED
        ARMING
        DRIVE
        BRAKE
        FAULT

    Braking and speed commands must remain mutually exclusive.

    A critical fault inhibits propulsion until deliberately reset.
    """

    def __init__(self):

        super().__init__('motor_arbiter')

        # ============================================================
        # PARAMETERS
        # ============================================================

        defaults = {

            # INPUT TOPICS

            'raw_speed_topic':
                '/commands/motor/speed_raw',

            'brake_input_topic':
                '/brake/selected_current',

            'brake_health_topic':
                '/safety/brake_arbiter_healthy',

            'drive_permission_topic':
                '/safety/drive_permitted',

            # OUTPUT TOPICS

            'motor_speed_topic':
                '/commands/motor/speed',

            'motor_brake_topic':
                '/commands/motor/brake',

            'state_topic':
                '/motor_arbiter/state',

            'fault_topic':
                '/motor_arbiter/fault',

            # CONTROL FREQUENCY

            'control_rate': 100.0,

            # WATCHDOGS

            'speed_command_timeout': 0.15,

            'brake_command_timeout': 0.10,

            'brake_health_timeout': 0.10,

            'drive_permission_timeout': 0.15,

            # BRAKING LIMITS

            'max_brake_current': 60.0,

            'fault_brake_current': 30.0,

            'disarmed_brake_current': 30.0,

            'brake_activation_threshold': 0.10,

            # ARMING

            'neutral_speed_erpm': 1.0,

            'arm_request_timeout': 0.30,

            'arm_settle_time': 0.05,
            'require_mode_manager': False,
            'mode_manager_timeout': 0.15,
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

            'control_rate',
            'mode_manager_timeout',

            'speed_command_timeout',

            'brake_command_timeout',

            'brake_health_timeout',

            'drive_permission_timeout',

            'max_brake_current',

            'fault_brake_current',

            'disarmed_brake_current',

            'arm_request_timeout',

        ]:

            value = getattr(self, name)

            if not math.isfinite(value) or value <= 0.0:

                raise ValueError(
                    f'Invalid parameter: {name}'
                )

        if self.max_brake_current > 60.0:

            raise ValueError(
                'Global brake ceiling cannot exceed 60 A'
            )

        for name in [

            'fault_brake_current',

            'disarmed_brake_current',

        ]:

            if getattr(self, name) > self.max_brake_current:

                raise ValueError(
                    f'{name} exceeds maximum brake current'
                )

        for name in [

            'brake_activation_threshold',

            'neutral_speed_erpm',

            'arm_settle_time',

        ]:

            value = getattr(self, name)

            if not math.isfinite(value) or value < 0.0:

                raise ValueError(
                    f'Invalid parameter: {name}'
                )

        if (
            self.brake_activation_threshold
            >= self.max_brake_current
        ):

            raise ValueError(
                'Brake activation threshold exceeds current limit'
            )

        if (
            self.arm_settle_time
            >= self.arm_request_timeout
        ):

            raise ValueError(
                'Arming settle time must be shorter than arming timeout'
            )

        # ============================================================
        # INTERNAL STATE
        # ============================================================

        self.latest_raw_speed = 0.0

        self.latest_brake_current = 0.0

        self.brake_healthy = False

        self.drive_permitted = False

        self.last_speed_time = None

        self.last_brake_time = None

        self.last_health_time = None

        self.last_permission_time = None

        # ============================================================
        # ARMING STATE
        # ============================================================

        self.armed = False

        self.release_seen = False

        self.arm_requested = False

        self.arm_request_time = None

        self.arm_ready_since = None

        # ============================================================
        # FAULT STATE
        # ============================================================

        self.fault_latched = False

        self.fault_reason = ''

        self.state = 'DISARMED'

        # ============================================================
        # COMMAND SEQUENCING
        # ============================================================

        self.speed_sequence = 0

        self.blocked_speed_sequence = 0

        self.last_applied_brake = 0.0

        # ============================================================
        # QUALITY OF SERVICE
        # ============================================================

        qos = QoSProfile(depth=1)

        # ============================================================
        # SUBSCRIBERS
        # ============================================================

        self.speed_sub = self.create_subscription(

            Float64,

            self.raw_speed_topic,

            self.speed_callback,

            qos
        )

        self.brake_sub = self.create_subscription(

            Float64,

            self.brake_input_topic,

            self.brake_callback,

            qos
        )

        self.health_sub = self.create_subscription(

            Bool,

            self.brake_health_topic,

            self.health_callback,

            qos
        )

        self.permission_sub = self.create_subscription(

            Bool,

            self.drive_permission_topic,

            self.permission_callback,

            qos
        )

        self.mode_session = None
        self.retired_mode_sessions = set()
        self.mode_sequence = 0
        self.mode_ready = False
        self.mode_confirm_time = None
        self.arm_challenge = 0
        self.mode_stop = True
        self.mode_stop_time = None
        if self.require_mode_manager:
            self.create_subscription(
                UInt64MultiArray, '/drive_mode/heartbeat', self.mode_heartbeat_callback, qos
            )
            self.mode_challenge_pub = self.create_publisher(
                UInt64MultiArray, '/drive_mode/arm_challenge', qos
            )

        # ============================================================
        # PUBLISHERS
        # ============================================================

        self.speed_pub = self.create_publisher(

            Float64,

            self.motor_speed_topic,

            qos
        )

        self.brake_pub = self.create_publisher(

            Float64,

            self.motor_brake_topic,

            qos
        )

        self.state_pub = self.create_publisher(

            String,

            self.state_topic,

            qos
        )

        self.fault_pub = self.create_publisher(

            String,

            self.fault_topic,

            qos
        )

        # ============================================================
        # FAULT RESET SERVICE
        # ============================================================

        self.reset_service = self.create_service(

            Trigger,

            '/motor_arbiter/reset_fault',

            self.reset_fault_callback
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
            'Motor Arbiter V2.1 started in DISARMED state'
        )

    # ================================================================
    # RAW MOTOR SPEED CALLBACK
    # ================================================================

    def speed_callback(self, msg):

        value = float(msg.data)

        if not math.isfinite(value):

            self.last_speed_time = None

            self.latch_fault(
                'Invalid raw speed command'
            )

            return

        self.latest_raw_speed = value

        self.last_speed_time = time.monotonic()

        self.speed_sequence += 1

        # Reject a pending arm attempt if a nonzero
        # propulsion command is received.

        if self.arm_requested:

            if abs(value) > self.neutral_speed_erpm:

                self.cancel_arming(
                    'Nonzero speed during arming'
                )

    # ================================================================
    # BRAKE CURRENT CALLBACK
    # ================================================================

    def brake_callback(self, msg):

        requested = float(msg.data)

        if (
            not math.isfinite(requested)

            or requested < 0.0
        ):

            self.last_brake_time = None

            self.latch_fault(
                'Invalid brake current request'
            )

            return

        self.latest_brake_current = min(

            requested,

            self.max_brake_current
        )

        self.last_brake_time = time.monotonic()

        if (
            self.latest_brake_current
            > self.brake_activation_threshold
        ):

            self.arm_ready_since = None

    # ================================================================
    # BRAKE HEALTH CALLBACK
    # ================================================================

    def health_callback(self, msg):

        self.brake_healthy = bool(msg.data)

        self.last_health_time = time.monotonic()

        if not self.brake_healthy:

            self.arm_ready_since = None

            if self.armed:

                self.latch_fault(
                    'Brake request arbiter unhealthy'
                )

            elif self.arm_requested:

                self.cancel_arming(
                    'Braking system unhealthy'
                )

    # ================================================================
    # DRIVE PERMISSION CALLBACK
    # ================================================================

    def permission_callback(self, msg):

        previous_permission = self.drive_permitted

        now = time.monotonic()

        previous_fresh = self.is_fresh(

            self.last_permission_time,

            self.drive_permission_timeout
        )

        if self.armed and not previous_fresh:

            self.latch_fault(
                'Drive permission interrupted'
            )

        self.drive_permitted = bool(msg.data)

        self.last_permission_time = now

        # ------------------------------------------------------------
        # DEADMAN RELEASE
        # ------------------------------------------------------------

        if not self.drive_permitted:

            self.armed = False

            self.arm_requested = False

            self.arm_request_time = None

            self.arm_ready_since = None

            self.release_seen = True

            self.blocked_speed_sequence = (
                self.speed_sequence
            )

            return

        # ------------------------------------------------------------
        # DELIBERATE FALSE-TO-TRUE TRANSITION
        # ------------------------------------------------------------

        if not previous_permission:

            if (
                self.release_seen

                and not self.fault_latched
                and self.mode_allows_arm()
            ):

                self.arm_requested = True

                self.arm_request_time = now
                self.mode_confirm_time = None
                self.arm_challenge = time.monotonic_ns()

                self.arm_ready_since = None

            self.release_seen = False

    def mode_heartbeat_callback(self, msg):
        # One ordered message binds readiness, stop and confirmation to the session.
        if len(msg.data) != 5:
            return
        session, sequence, ready, stop, confirmation = msg.data
        if not session or not sequence or ready not in (0, 1) or stop not in (0, 1):
            return
        if session in self.retired_mode_sessions:
            return
        if session != self.mode_session:
            if self.mode_session is not None:
                self.retired_mode_sessions.add(self.mode_session)
                self.mode_session = None
                self.mode_ready = False
                self.mode_stop_time = None
                self.mode_confirm_time = None
                if self.armed or self.arm_requested:
                    self.latch_fault('Drive mode manager session changed')
            if (
                self.armed or self.arm_requested or self.fault_latched
                or self.drive_permitted or not self.release_seen
                or not self.is_fresh(self.last_permission_time, self.drive_permission_timeout)
                or not ready or stop or confirmation
            ):
                return
            self.mode_session = session
            self.mode_sequence = 0
        if sequence <= self.mode_sequence:
            return

        now = time.monotonic()
        if (
            self.mode_stop_time is not None
            and not self.is_fresh(self.mode_stop_time, self.mode_manager_timeout)
        ):
            if self.armed:
                self.latch_fault('Drive mode manager stop or heartbeat timeout')
            elif self.arm_requested:
                self.cancel_arming('Mode manager heartbeat interrupted')
        self.mode_sequence = sequence
        self.mode_ready = bool(ready)
        self.mode_stop = bool(stop)
        self.mode_stop_time = now
        self.mode_confirm_time = (
            now if self.arm_requested and ready and not stop
            and confirmation == self.arm_challenge else None
        )
        if stop and self.armed:
            self.latch_fault('Drive mode stop requested')
        elif self.arm_requested and (stop or not ready):
            self.cancel_arming('Mode manager readiness withdrawn or stop requested')

    def mode_manager_healthy(self):
        return not self.require_mode_manager or (
            self.mode_session is not None and not self.mode_stop
            and self.is_fresh(self.mode_stop_time, self.mode_manager_timeout)
        )

    def mode_allows_arm(self):
        return self.mode_manager_healthy() and (
            not self.require_mode_manager or self.mode_ready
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
    # BRAKING SYSTEM HEALTH
    # ================================================================

    def braking_system_healthy(self):

        return (

            self.brake_healthy

            and self.is_fresh(

                self.last_brake_time,

                self.brake_command_timeout
            )

            and self.is_fresh(

                self.last_health_time,

                self.brake_health_timeout
            )
        )

    # ================================================================
    # CANCEL ARMING
    # ================================================================

    def cancel_arming(self, reason):

        self.arm_requested = False

        self.arm_request_time = None

        self.arm_ready_since = None

        self.armed = False

        self.get_logger().warn(

            f'Arming rejected: {reason}. '

            'Release and press L1 again.'
        )

    # ================================================================
    # LATCH FAULT
    # ================================================================

    def latch_fault(self, reason):

        if not self.fault_latched:

            self.fault_reason = reason

            self.get_logger().error(

                f'MOTOR FAULT: {reason}'
            )

        self.fault_latched = True

        self.armed = False

        self.arm_requested = False

        self.arm_request_time = None

        self.arm_ready_since = None

    # ================================================================
    # RESET FAULT SERVICE
    # ================================================================

    def reset_fault_callback(self, request, response):

        if self.drive_permitted:

            response.success = False

            response.message = (
                'Release L1 before resetting the fault'
            )

            return response

        if not self.is_fresh(

            self.last_permission_time,

            self.drive_permission_timeout
        ):

            response.success = False

            response.message = (
                'Drive permission source unavailable'
            )

            return response

        if not self.braking_system_healthy():

            response.success = False

            response.message = (
                'Braking system unhealthy'
            )

            return response

        # Reset does not arm the motor.

        self.fault_latched = False

        self.fault_reason = ''

        self.armed = False

        self.arm_requested = False

        self.arm_request_time = None

        self.arm_ready_since = None

        self.release_seen = True

        self.blocked_speed_sequence = (
            self.speed_sequence
        )

        response.success = True

        response.message = (
            'Fault cleared. Motor remains disarmed.'
        )

        return response

    # ================================================================
    # STATE DIAGNOSTICS
    # ================================================================

    def publish_state(self, state):

        if state != self.state:

            self.get_logger().info(

                f'{self.state} -> {state}'
            )

            self.state = state

        state_msg = String()

        state_msg.data = self.state

        self.state_pub.publish(state_msg)

        fault_msg = String()

        fault_msg.data = self.fault_reason

        self.fault_pub.publish(fault_msg)

    # ================================================================
    # EXCLUSIVE BRAKE OUTPUT
    # ================================================================

    def publish_brake(self, requested_current):

        current = min(

            max(requested_current, 0.0),

            self.max_brake_current
        )

        msg = Float64()

        msg.data = float(current)

        self.brake_pub.publish(msg)

        self.last_applied_brake = current

        self.blocked_speed_sequence = (
            self.speed_sequence
        )

        # No speed packets are published here.

    # ================================================================
    # EXCLUSIVE SPEED OUTPUT
    # ================================================================

    def publish_speed(self, requested_speed):

        msg = Float64()

        msg.data = float(requested_speed)

        self.speed_pub.publish(msg)

        self.last_applied_brake = 0.0

        # No brake packets are published here.

    # ================================================================
    # ARMING EVALUATION
    # ================================================================

    def evaluate_arming(

        self,

        now,

        speed_fresh,

        permission_fresh,

        brake_healthy,

        requested_brake

    ):

        if not self.arm_requested:

            return

        if (

            self.arm_request_time is None

            or now - self.arm_request_time
                > self.arm_request_timeout
        ):

            self.cancel_arming(
                'Arming timeout'
            )

            return

        if (

            not permission_fresh

            or not self.drive_permitted

            or not brake_healthy
            or not self.mode_allows_arm()
        ):

            self.cancel_arming(
                'Safety conditions not satisfied'
            )

            return

        if (

            speed_fresh

            and abs(self.latest_raw_speed)
                > self.neutral_speed_erpm
        ):

            self.cancel_arming(
                'Throttle is not neutral'
            )

            return

        if self.require_mode_manager:
            self.mode_challenge_pub.publish(
                UInt64MultiArray(data=[self.mode_session, self.arm_challenge])
            )
            if not self.is_fresh(self.mode_confirm_time, self.mode_manager_timeout):
                self.arm_ready_since = None
                return

        neutral_speed = (

            speed_fresh

            and abs(self.latest_raw_speed)
                <= self.neutral_speed_erpm
        )

        zero_brake_request = (

            requested_brake
            <= self.brake_activation_threshold
        )

        ready = (

            neutral_speed

            and zero_brake_request
        )

        if not ready:

            self.arm_ready_since = None

            return

        # Require stable neutral conditions for the
        # configured settling period.

        if self.arm_ready_since is None:

            self.arm_ready_since = now

        if (

            now - self.arm_ready_since
            < self.arm_settle_time
        ):

            return

        self.armed = True

        self.arm_requested = False

        self.arm_request_time = None

        self.arm_ready_since = None

        self.blocked_speed_sequence = (
            self.speed_sequence
        )

        self.get_logger().info(
            'Motor arbiter armed successfully'
        )

    # ================================================================
    # MAIN CONTROL LOOP
    # ================================================================

    def control_loop(self):

        now = time.monotonic()

        permission_fresh = self.is_fresh(

            self.last_permission_time,

            self.drive_permission_timeout
        )

        speed_fresh = self.is_fresh(

            self.last_speed_time,

            self.speed_command_timeout
        )

        brake_fresh = self.is_fresh(

            self.last_brake_time,

            self.brake_command_timeout
        )

        brake_healthy = self.braking_system_healthy()

        requested_brake = (

            self.latest_brake_current

            if brake_fresh

            else 0.0
        )

        # ============================================================
        # CRITICAL WATCHDOGS
        # ============================================================

        if self.armed:

            if not self.mode_manager_healthy():
                self.latch_fault('Drive mode manager stop or heartbeat timeout')

            elif not permission_fresh:

                self.latch_fault(
                    'Drive permission timeout'
                )

            elif not brake_healthy:

                self.latch_fault(
                    'Braking system fault or timeout'
                )

            elif not speed_fresh:

                self.latch_fault(
                    'Raw speed command timeout'
                )

        # ============================================================
        # FAULT MODE
        # ============================================================

        if self.fault_latched:

            self.publish_state('FAULT')

            self.publish_brake(

                max(

                    self.fault_brake_current,

                    requested_brake
                )
            )

            return

        # ============================================================
        # DRIVE PERMISSION LOST
        # ============================================================

        if (

            not permission_fresh

            or not self.drive_permitted
        ):

            self.armed = False

            self.arm_requested = False

            self.arm_request_time = None

            self.arm_ready_since = None

        # ============================================================
        # ARMING
        # ============================================================

        if not self.armed and self.arm_requested:

            self.evaluate_arming(

                now,

                speed_fresh,

                permission_fresh,

                brake_healthy,

                requested_brake
            )

        # ============================================================
        # DISARMED / ARMING MODE
        # ============================================================

        if not self.armed:

            if self.arm_requested:

                self.publish_state('ARMING')

            else:

                self.publish_state('DISARMED')

            self.publish_brake(

                max(

                    self.disarmed_brake_current,

                    requested_brake
                )
            )

            return

        # ============================================================
        # ACTIVE BRAKING MODE
        # ============================================================

        if (

            requested_brake
            > self.brake_activation_threshold
        ):

            self.publish_state('BRAKE')

            self.publish_brake(requested_brake)

            return

        # ============================================================
        # WAIT FOR FRESH SPEED AFTER BRAKING
        # ============================================================

        if (

            self.speed_sequence
            <= self.blocked_speed_sequence
        ):

            self.publish_state('BRAKE')

            msg = Float64()

            msg.data = float(
                self.last_applied_brake
            )

            self.brake_pub.publish(msg)

            return

        # ============================================================
        # NORMAL PROPULSION
        # ============================================================

        self.publish_state('DRIVE')

        self.publish_speed(
            self.latest_raw_speed
        )


def main(args=None):

    rclpy.init(args=args)

    node = MotorArbiter()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        node.destroy_node()

        rclpy.shutdown()


if __name__ == '__main__':

    main()