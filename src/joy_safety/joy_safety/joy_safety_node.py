#!/usr/bin/env python3

import math
import time

import rclpy

from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import QoSProfile

from sensor_msgs.msg import Joy
from std_msgs.msg import Float64, Bool, String


class JoySafety(Node):
    """
    Global human safety controller for the F1TENTH race car.

    Responsibilities:
        - Proportional L2 braking.
        - L1 deadman braking.
        - Handbrake emergency braking.
        - Joystick timeout monitoring.
        - Neutral-input rearming.
        - Continuous drive permission publishing.

    This node does not directly command the VESC.
    """

    def __init__(self):
        super().__init__('joy_safety')

        # ============================================================
        # PARAMETERS
        # ============================================================

        defaults = {

            # INPUT TOPICS
            'joy_topic': '/joy',

            # OUTPUT TOPICS
            'manual_brake_topic': '/brake/manual/current',

            'deadman_brake_topic': '/brake/deadman/current',

            'drive_permission_topic': '/safety/drive_permitted',

            'state_topic': '/joy_safety/state',

            # CONTROLLER MAPPING
            'deadman_button': 4,
            'handbrake_button': 6,

            'brake_axis': 3,
            'throttle_axis': 4,

            # TRIGGER CALIBRATION
            'trigger_released_value': 1.0,
            'trigger_pressed_value': -1.0,

            'brake_deadzone': 0.05,
            'throttle_deadzone': 0.05,

            # BRAKING CURRENT
            'manual_max_brake_current': 30.0,
            'deadman_brake_current': 30.0,

            # WATCHDOG
            'joy_timeout_sec': 0.15,

            # CONTROL LOOP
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
        # VALIDATE PARAMETERS
        # ============================================================

        for name in [
            'deadman_button',
            'handbrake_button',
            'brake_axis',
            'throttle_axis'
        ]:

            if getattr(self, name) < 0:
                raise ValueError(f'Invalid controller index: {name}')

        for name in [
            'manual_max_brake_current',
            'deadman_brake_current'
        ]:

            value = getattr(self, name)

            if not math.isfinite(value) or not 0.0 < value <= 60.0:
                raise ValueError(f'Invalid brake current: {name}')

        for name in [
            'control_rate',
            'joy_timeout_sec'
        ]:

            value = getattr(self, name)

            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f'Invalid parameter: {name}')

        for name in [
            'brake_deadzone',
            'throttle_deadzone'
        ]:

            value = getattr(self, name)

            if not math.isfinite(value) or not 0.0 <= value < 1.0:
                raise ValueError(f'Invalid deadzone: {name}')

        if not (
            math.isfinite(self.trigger_released_value)
            and math.isfinite(self.trigger_pressed_value)
        ):
            raise ValueError('Invalid trigger calibration')

        if self.trigger_released_value == self.trigger_pressed_value:
            raise ValueError('Trigger calibration values cannot match')

        # ============================================================
        # INTERNAL STATE
        # ============================================================

        self.last_joy_time = None

        self.deadman_held = False
        self.handbrake_held = False

        self.brake_fraction = 0.0
        self.throttle_fraction = 0.0

        self.drive_permitted = False

        # Prevent arming if L1 is already held at startup.
        self.release_seen = False

        self.input_valid = False

        self.previous_state = None

        # ============================================================
        # QOS
        # ============================================================

        qos = QoSProfile(depth=1)

        # ============================================================
        # SUBSCRIBER
        # ============================================================

        self.joy_sub = self.create_subscription(
            Joy,
            self.joy_topic,
            self.joy_callback,
            qos
        )

        # ============================================================
        # PUBLISHERS
        # ============================================================

        self.manual_brake_pub = self.create_publisher(
            Float64,
            self.manual_brake_topic,
            qos
        )

        self.deadman_brake_pub = self.create_publisher(
            Float64,
            self.deadman_brake_topic,
            qos
        )

        self.permission_pub = self.create_publisher(
            Bool,
            self.drive_permission_topic,
            qos
        )

        self.state_pub = self.create_publisher(
            String,
            self.state_topic,
            qos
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
            'Joy Safety started — vehicle DISARMED'
        )

        self.get_logger().info(
            f'Manual braking maximum: '
            f'{self.manual_max_brake_current:.1f} A'
        )

        self.get_logger().info(
            f'Deadman braking current: '
            f'{self.deadman_brake_current:.1f} A'
        )

    # ================================================================
    # NORMALIZE TRIGGER
    # ================================================================

    def normalize_trigger(self, raw_value, deadzone):
        """
        Convert trigger input into a normalized 0.0-1.0 value.

        Released trigger = 0.0
        Fully pressed trigger = 1.0
        """

        fraction = (
            raw_value - self.trigger_released_value
        ) / (
            self.trigger_pressed_value
            - self.trigger_released_value
        )

        fraction = max(
            0.0,
            min(fraction, 1.0)
        )

        if fraction <= deadzone:
            return 0.0

        # Rescale after applying the deadzone.
        return (
            fraction - deadzone
        ) / (
            1.0 - deadzone
        )

    # ================================================================
    # INVALID INPUT / DISCONNECT HANDLING
    # ================================================================

    def invalidate_joystick(self):

        self.input_valid = False
        self.last_joy_time = None

        self.drive_permitted = False
        self.release_seen = False

        self.deadman_held = False
        self.handbrake_held = False

        self.brake_fraction = 0.0
        self.throttle_fraction = 0.0

    # ================================================================
    # JOYSTICK CALLBACK
    # ================================================================

    def joy_callback(self, msg):

        # If joystick communication expired before this message
        # arrived, require a new release-and-press sequence.

        if self.last_joy_time is not None and not self.joystick_is_fresh():
            # Publish the lost-permission sample before admitting any new frame.
            self.control_loop()

        # ------------------------------------------------------------
        # VALIDATE MESSAGE LENGTH
        # ------------------------------------------------------------

        required_button = max(
            self.deadman_button,
            self.handbrake_button
        )

        required_axis = max(
            self.brake_axis,
            self.throttle_axis
        )

        if (
            len(msg.buttons) <= required_button
            or len(msg.axes) <= required_axis
        ):

            self.invalidate_joystick()
            self.control_loop()

            return

        # ------------------------------------------------------------
        # READ CONTROLLER INPUTS
        # ------------------------------------------------------------

        raw_brake = float(msg.axes[self.brake_axis])

        raw_throttle = float(msg.axes[self.throttle_axis])

        deadman_value = msg.buttons[self.deadman_button]

        handbrake_value = msg.buttons[self.handbrake_button]

        # ------------------------------------------------------------
        # VALIDATE NUMERIC VALUES
        # ------------------------------------------------------------

        if (
            not math.isfinite(raw_brake)
            or not math.isfinite(raw_throttle)
            or not -1.01 <= raw_brake <= 1.01
            or not -1.01 <= raw_throttle <= 1.01
            or deadman_value not in (0, 1)
            or handbrake_value not in (0, 1)
        ):

            self.invalidate_joystick()
            self.control_loop()

            return

        self.input_valid = True
        self.last_joy_time = time.monotonic()

        previous_deadman = self.deadman_held

        self.deadman_held = deadman_value == 1

        self.handbrake_held = handbrake_value == 1

        # ------------------------------------------------------------
        # NORMALIZE L2 AND R2
        # ------------------------------------------------------------

        self.brake_fraction = self.normalize_trigger(
            raw_brake,
            self.brake_deadzone
        )

        self.throttle_fraction = self.normalize_trigger(
            raw_throttle,
            self.throttle_deadzone
        )

        # ------------------------------------------------------------
        # HAND BRAKE
        # ------------------------------------------------------------

        if self.handbrake_held:

            self.drive_permitted = False
            self.release_seen = False

        # ------------------------------------------------------------
        # DEADMAN RELEASE
        # ------------------------------------------------------------

        elif not self.deadman_held:

            self.drive_permitted = False

            self.release_seen = True

        # ------------------------------------------------------------
        # DELIBERATE ARMING
        # ------------------------------------------------------------

        elif not previous_deadman:

            neutral_throttle = (
                self.throttle_fraction == 0.0
            )

            neutral_brake = (
                self.brake_fraction == 0.0
            )

            self.drive_permitted = (
                self.release_seen
                and neutral_throttle
                and neutral_brake
            )

            self.release_seen = False

        # Publish immediately on joystick updates rather than
        # waiting exclusively for the next 100 Hz timer.

        self.control_loop()

    # ================================================================
    # JOYSTICK WATCHDOG
    # ================================================================

    def joystick_is_fresh(self):

        if not self.input_valid:
            return False

        if self.last_joy_time is None:
            return False

        age = time.monotonic() - self.last_joy_time

        return 0.0 <= age <= self.joy_timeout_sec

    # ================================================================
    # PUBLISH BRAKE REQUESTS
    # ================================================================

    def publish_requests(
        self,
        manual_current,
        deadman_current,
        permission
    ):

        manual_msg = Float64()
        manual_msg.data = float(manual_current)

        deadman_msg = Float64()
        deadman_msg.data = float(deadman_current)

        permission_msg = Bool()
        permission_msg.data = bool(permission)

        # Report denied permission before publishing stop currents.
        # On arming, publish current requests before permission.
        # Delivery across separate ROS topics is not atomic.

        if not permission:
            self.permission_pub.publish(permission_msg)

        self.manual_brake_pub.publish(manual_msg)

        self.deadman_brake_pub.publish(deadman_msg)

        if permission:
            self.permission_pub.publish(permission_msg)

    # ================================================================
    # STATE DIAGNOSTICS
    # ================================================================

    def publish_state(self, state):

        if state != self.previous_state:

            self.get_logger().info(
                f'Joy Safety: {state}'
            )

            self.previous_state = state

        msg = String()
        msg.data = state

        self.state_pub.publish(msg)

    # ================================================================
    # MAIN SAFETY LOOP
    # ================================================================

    def control_loop(self):

        # ------------------------------------------------------------
        # JOYSTICK FAILURE
        # ------------------------------------------------------------

        if not self.joystick_is_fresh():

            self.invalidate_joystick()

            self.publish_requests(
                0.0,
                self.deadman_brake_current,
                False
            )

            self.publish_state('JOYSTICK_UNAVAILABLE')

            return

        # ------------------------------------------------------------
        # MANUAL BRAKING CURRENT
        # ------------------------------------------------------------

        manual_current = (
            self.brake_fraction
            * self.manual_max_brake_current
        )

        # ------------------------------------------------------------
        # EMERGENCY HAND BRAKE
        # ------------------------------------------------------------

        if self.handbrake_held:

            self.publish_requests(
                manual_current,
                self.deadman_brake_current,
                False
            )

            self.publish_state('HANDBRAKE')

            return

        # ------------------------------------------------------------
        # DEADMAN RELEASED
        # ------------------------------------------------------------

        if not self.deadman_held:

            self.publish_requests(
                manual_current,
                self.deadman_brake_current,
                False
            )

            self.publish_state('DEADMAN_RELEASED')

            return

        # ------------------------------------------------------------
        # ARMING CONDITIONS NOT SATISFIED
        # ------------------------------------------------------------

        if not self.drive_permitted:

            self.publish_requests(
                manual_current,
                self.deadman_brake_current,
                False
            )

            self.publish_state('WAITING_FOR_REARM')

            return

        # ------------------------------------------------------------
        # NORMAL OPERATION
        # ------------------------------------------------------------

        self.publish_requests(
            manual_current,
            0.0,
            True
        )

        if manual_current > 0.0:

            self.publish_state('MANUAL_BRAKING')

        else:

            self.publish_state('DRIVE_PERMITTED')


def main(args=None):

    rclpy.init(args=args)

    node = JoySafety()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':

    main()