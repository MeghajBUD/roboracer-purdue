#!/usr/bin/env python3

import math
import time

import rclpy

from rclpy.node import Node
from rclpy.clock import Clock, ClockType

from nav_msgs.msg import Odometry
from sensor_msgs.msg import Joy
from ackermann_msgs.msg import AckermannDriveStamped
from std_msgs.msg import Bool, Int32, UInt64, UInt64MultiArray


class ThrottleMix(Node):

    """
    F1TENTH manual propulsion and steering controller.

    Responsibilities:
        - Manual throttle control.
        - Steering.
        - Four forward gears.
        - Forward/reverse selection.
        - Throttle smoothing.
        - Minimum moving speed.
        - Manual propulsion inhibition.

    Active braking is handled independently by joy_safety,
    brake_request_arbiter and motor_arbiter.

    This node does not directly publish VESC brake commands.
    """

    def __init__(self):

        super().__init__('throttle_mix')

        # ============================================================
        # PARAMETERS - TOPICS
        # ============================================================

        defaults = {

            'joy_topic': '/joy',
            'cmd_topic': '/teleop',
            'gear_topic': '/current_gear',
            'require_manual_enable': False,
            'manual_enable_timeout': 0.15,
            'allow_reverse': True,
            'direction_odom_timeout': 0.20,
            'direction_standstill_mps': 0.05,

            # ========================================================
            # STEERING
            # ========================================================

            'max_steer_rad': 0.28,

            # ========================================================
            # GEARS
            # ========================================================

            'gear_max_speeds_mps': [
                1.5, 3.0, 6.0, 6.30
            ],

            'gear_accel_rates': [
                0.06, 0.10, 0.15, 0.20
            ],

            'max_reverse_mps': 1.0,

            # ========================================================
            # MOTOR DEADZONE
            # ========================================================

            'min_moving_speed_mps': 0.60,

            'stop_eps_mps': 0.02,

            # ========================================================
            # CONTROLLER MAPPING
            # ========================================================

            'steering_axis': 0,

            'throttle_axis': 4,

            'brake_axis': 3,

            'deadman_button': 4,

            'reverse_button': 5,

            'handbrake_button': 6,

            'gear_up_button': 3,

            'gear_down_button': 1,

            # ========================================================
            # TRIGGER DEADZONES
            # ========================================================

            'throttle_deadzone': 0.05,

            'brake_deadzone': 0.05,

            # ========================================================
            # WATCHDOG
            # ========================================================

            'joy_timeout_sec': 0.15,

            'stop_publish_hz': 30.0,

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

        if len(self.gear_max_speeds_mps) == 0:

            raise ValueError('At least one gear is required')

        if len(self.gear_max_speeds_mps) != len(
            self.gear_accel_rates
        ):

            raise ValueError(
                'Gear speeds and acceleration rates '
                'must have equal lengths'
            )

        for speed in self.gear_max_speeds_mps:

            if not math.isfinite(speed) or speed <= 0.0:

                raise ValueError('Invalid gear speed')

        for rate in self.gear_accel_rates:

            if not math.isfinite(rate) or not 0.0 < rate <= 1.0:

                raise ValueError('Invalid gear acceleration rate')

        for name in [
            'steering_axis',
            'throttle_axis',
            'brake_axis',
            'deadman_button',
            'reverse_button',
            'handbrake_button',
            'gear_up_button',
            'gear_down_button',
        ]:

            if getattr(self, name) < 0:

                raise ValueError(f'Invalid index: {name}')

        for name in [
            'max_steer_rad',
            'max_reverse_mps',
            'min_moving_speed_mps',
            'joy_timeout_sec',
            'stop_publish_hz',
        ]:

            value = getattr(self, name)

            if not math.isfinite(value) or value <= 0.0:

                raise ValueError(f'Invalid parameter: {name}')

        for name in [
            'throttle_deadzone',
            'brake_deadzone',
        ]:

            value = getattr(self, name)

            if not math.isfinite(value) or not 0.0 <= value < 1.0:

                raise ValueError(f'Invalid deadzone: {name}')

        if (
            not math.isfinite(self.stop_eps_mps)
            or not 0.0 <= self.stop_eps_mps
                < self.min_moving_speed_mps
        ):

            raise ValueError('Invalid stop_eps_mps')

        # ============================================================
        # INTERNAL STATE
        # ============================================================

        self.num_gears = len(
            self.gear_max_speeds_mps
        )

        self.drive_mode = 'DRIVE'

        self.current_gear = 0

        self.prev_speed = 0.0

        self.prev_shift = 0

        self.prev_gear_up = 0

        self.prev_gear_down = 0

        self.last_joy_time = None

        self.deadman_active = False

        self.release_seen = False

        self.throttle_locked = True

        # ============================================================
        # ROS SUBSCRIBERS
        # ============================================================

        self.manual_generation = 0
        self.manual_enable_time = None
        self.manual_engaged = False
        self.direction_pub = self.create_publisher(Bool, '/manual_drive/reverse_selected', 1)
        self.last_direction_odom = None
        self.measured_planar_speed = None
        if self.require_manual_enable:
            self.manual_direction_pub = self.create_publisher(
                UInt64MultiArray, '/manual_drive/direction', 1
            )
            self.create_subscription(Odometry, '/odom', self.direction_odom_callback, 1)
            self.create_subscription(
                UInt64, '/drive_mode/manual_enabled', self.manual_enable_callback, 1
            )

        self.sub_joy = self.create_subscription(

            Joy,

            self.joy_topic,

            self.joy_callback,

            1
        )

        # ============================================================
        # ROS PUBLISHERS
        # ============================================================

        self.drive_pub = self.create_publisher(

            AckermannDriveStamped,

            self.cmd_topic,

            1
        )

        self.gear_pub = self.create_publisher(

            Int32,

            self.gear_topic,

            1
        )

        # ============================================================
        # WATCHDOG TIMER
        # ============================================================

        self.steady_clock = Clock(
            clock_type=ClockType.STEADY_TIME
        )

        self.watchdog_timer = self.create_timer(

            1.0 / self.stop_publish_hz,

            self.watchdog_callback,

            clock=self.steady_clock
        )

        self.get_logger().info(
            'Throttle Mix loaded — active braking '
            'handled by joy_safety'
        )

    # ================================================================
    # JOYSTICK VALIDATION
    # ================================================================

    def valid_joy_message(self, msg):

        required_axis = max(

            self.steering_axis,

            self.throttle_axis,

            self.brake_axis
        )

        required_button = max(

            self.deadman_button,

            self.reverse_button,

            self.handbrake_button,

            self.gear_up_button,

            self.gear_down_button
        )

        if len(msg.axes) <= required_axis:

            return False

        if len(msg.buttons) <= required_button:

            return False

        for index in [
            self.steering_axis,
            self.throttle_axis,
            self.brake_axis
        ]:

            value = msg.axes[index]

            if (
                not math.isfinite(value)
                or not -1.01 <= value <= 1.01
            ):

                return False

        for index in [
            self.deadman_button,
            self.reverse_button,
            self.handbrake_button,
            self.gear_up_button,
            self.gear_down_button
        ]:

            if msg.buttons[index] not in (0, 1):

                return False

        return True

    # ================================================================
    # TRIGGER NORMALIZATION
    # ================================================================

    def normalize_trigger(self, value):

        return max(

            0.0,

            min(

                (1.0 - value) / 2.0,

                1.0
            )
        )

    # ================================================================
    # JOYSTICK FRESHNESS
    # ================================================================

    def joystick_is_fresh(self):

        if self.last_joy_time is None:

            return False

        age = time.monotonic() - self.last_joy_time

        return (
            0.0 <= age <= self.joy_timeout_sec
        )

    # ================================================================
    # JOYSTICK CALLBACK
    # ================================================================

    def manual_enable_callback(self, msg):
        now = time.monotonic()
        if not self.manual_enable_fresh(now) or msg.data != self.manual_generation:
            self.reset_manual_state()
        self.manual_generation = msg.data
        self.manual_enable_time = now

    def manual_enable_fresh(self, now):
        return (
            self.manual_generation != 0 and self.manual_enable_time is not None
            and 0.0 <= now - self.manual_enable_time <= self.manual_enable_timeout
        )

    def reset_manual_state(self):
        if not self.manual_engaged:
            return
        self.manual_engaged = False
        self.drive_mode = 'DRIVE'
        self.current_gear = 0
        self.prev_speed = 0.0
        # A button held across the boundary must be released before its next edge.
        self.prev_shift = self.prev_gear_up = self.prev_gear_down = 1
        self.last_joy_time = None
        self.deadman_active = False
        self.release_seen = False
        self.throttle_locked = True
        self.gear_pub.publish(Int32(data=1))
        self.direction_pub.publish(Bool(data=False))

    def direction_odom_callback(self, msg):
        velocity = msg.twist.twist.linear
        speed = math.hypot(velocity.x, velocity.y)
        self.measured_planar_speed = speed if math.isfinite(speed) else None
        self.last_direction_odom = time.monotonic()

    def change_direction(self, gas, steer):
        stationary = (
            not self.require_manual_enable
            or (self.measured_planar_speed is not None
                and self.measured_planar_speed <= self.direction_standstill_mps
                and 0.0 <= time.monotonic() - self.last_direction_odom
                <= self.direction_odom_timeout)
        )
        reverse_available = (
            self.allow_reverse and
            (not self.require_manual_enable or self.max_reverse_mps >= self.min_moving_speed_mps)
        )
        if gas != 0.0 or abs(self.prev_speed) > self.stop_eps_mps or not stationary:
            self.get_logger().warn('Direction change requires neutral throttle and fresh standstill')
        elif self.drive_mode == 'DRIVE' and not reverse_available:
            self.get_logger().warn('Reverse unavailable at the configured speed limits')
        else:
            self.drive_mode = 'REVERSE' if self.drive_mode == 'DRIVE' else 'DRIVE'
            self.direction_pub.publish(Bool(data=self.drive_mode == 'REVERSE'))
            self.get_logger().info(f'Manual direction: {self.drive_mode}')
        self.throttle_locked = True
        self.publish_stop(steer)

    def joy_callback(self, msg):

        if self.require_manual_enable:
            if not self.manual_enable_fresh(time.monotonic()):
                self.reset_manual_state()
                return
            if not self.manual_engaged:
                self.prev_shift = self.prev_gear_up = self.prev_gear_down = 1
                self.manual_engaged = True

        if not self.joystick_is_fresh():
            self.invalidate_joystick()

        if not self.valid_joy_message(msg):
            self.invalidate_joystick()
            self.publish_stop()
            return

        self.last_joy_time = time.monotonic()

        # ============================================================
        # READ CONTROLLER
        # ============================================================

        deadman = (
            msg.buttons[self.deadman_button] == 1
        )

        handbrake = (
            msg.buttons[self.handbrake_button] == 1
        )

        shift = msg.buttons[self.reverse_button]

        gear_up = msg.buttons[self.gear_up_button]

        gear_down = msg.buttons[self.gear_down_button]

        # Track rising button edges.

        shift_pressed = (
            shift == 1 and self.prev_shift == 0
        )

        gear_up_pressed = (
            gear_up == 1 and self.prev_gear_up == 0
        )

        gear_down_pressed = (
            gear_down == 1 and self.prev_gear_down == 0
        )

        self.prev_shift = shift

        self.prev_gear_up = gear_up

        self.prev_gear_down = gear_down

        # ============================================================
        # STEERING
        # ============================================================

        steer = (

            max(

                -1.0,

                min(
                    msg.axes[self.steering_axis],
                    1.0
                )
            )

            * self.max_steer_rad
        )

        # ============================================================
        # THROTTLE AND BRAKE TRIGGERS
        # ============================================================

        gas = self.normalize_trigger(

            msg.axes[self.throttle_axis]
        )

        brake = self.normalize_trigger(

            msg.axes[self.brake_axis]
        )

        if gas <= self.throttle_deadzone:

            gas = 0.0

        if brake <= self.brake_deadzone:

            brake = 0.0

        # ============================================================
        # HAND BRAKE
        # ============================================================

        if handbrake:

            self.deadman_active = False

            self.release_seen = False

            self.throttle_locked = True

            self.publish_stop(steer)

            return

        # Allow selection with L1 released, including recovery from a forward TTC stop.
        if self.require_manual_enable and shift_pressed:
            self.change_direction(gas, steer)
            return

        # ============================================================
        # DEADMAN RELEASE
        # ============================================================

        if not deadman:

            self.deadman_active = False

            self.release_seen = True

            self.throttle_locked = True

            self.publish_stop(steer)

            return

        # ============================================================
        # DEADMAN REARM
        # ============================================================

        if not self.deadman_active:

            self.deadman_active = (

                self.release_seen

                and gas == 0.0

                and brake == 0.0
            )

            self.release_seen = False

            self.throttle_locked = True

            self.publish_stop(steer)

            return

        # ============================================================
        # ACTIVE BRAKING PROPULSION INHIBIT
        # ============================================================
        #
        # L2 braking is calculated by joy_safety.
        #
        # This node only removes the propulsion request.
        # We do not subtract braking from target speed anymore.
        #

        if brake > 0.0:

            self.throttle_locked = True

            self.publish_stop(steer)

            return

        # ============================================================
        # NEUTRAL THROTTLE INTERLOCK
        # ============================================================
        #
        # Prevent acceleration immediately after releasing L2
        # while R2 is still held.
        #

        if self.throttle_locked:

            if gas == 0.0:

                self.throttle_locked = False

            self.publish_stop(steer)

            return

        # ============================================================
        # DRIVE / REVERSE TOGGLE
        # ============================================================

        if shift_pressed:
            self.change_direction(gas, steer)
            return

        # ============================================================
        # GEAR UP
        # ============================================================

        if gear_up_pressed:

            if self.current_gear < self.num_gears - 1:

                self.current_gear += 1

                self.get_logger().info(

                    f'GEAR UP: {self.current_gear + 1}'
                )

        # ============================================================
        # GEAR DOWN
        # ============================================================

        if gear_down_pressed:

            if self.current_gear > 0:

                self.current_gear -= 1

                self.get_logger().info(

                    f'GEAR DOWN: {self.current_gear + 1}'
                )

        gear_msg = Int32()

        gear_msg.data = self.current_gear + 1

        self.gear_pub.publish(gear_msg)

        # ============================================================
        # ZERO THROTTLE
        # ============================================================

        if gas == 0.0:

            self.publish_stop(steer)

            return

        # ============================================================
        # TARGET SPEED
        # ============================================================

        if self.drive_mode == 'DRIVE':

            max_forward = self.gear_max_speeds_mps[
                self.current_gear
            ]

            target_speed = gas * max_forward

        elif self.require_manual_enable:
            # Map the usable R2 range onto the existing motor floor through the ceiling.
            fraction = (gas - self.throttle_deadzone) / (1.0 - self.throttle_deadzone)
            floor = self.min_moving_speed_mps
            target_speed = -(floor + fraction * (self.max_reverse_mps - floor))
        else:
            target_speed = -(gas * self.max_reverse_mps)

        # ============================================================
        # ACCELERATION SMOOTHING
        # ============================================================

        accel_rate = self.gear_accel_rates[
            self.current_gear
        ]

        speed = (

            self.prev_speed

            + accel_rate

            * (target_speed - self.prev_speed)
        )

        # ============================================================
        # MOTOR DEADZONE
        # ============================================================

        speed = self.apply_command_deadband(speed)

        if self.drive_mode == 'DRIVE':

            speed = max(

                0.0,

                min(speed, max_forward)
            )

        else:

            speed = max(

                -self.max_reverse_mps,

                min(speed, 0.0)
            )

        self.prev_speed = speed

        # ============================================================
        # PUBLISH MANUAL ACHERMANN COMMAND
        # ============================================================

        self.publish_drive(speed, steer)

    # ================================================================
    # MOTOR COMMAND DEADZONE
    # ================================================================

    def apply_command_deadband(self, speed):

        if abs(speed) < self.stop_eps_mps:

            return 0.0

        if abs(speed) < self.min_moving_speed_mps:

            return math.copysign(

                self.min_moving_speed_mps,

                speed
            )

        return speed

    # ================================================================
    # WATCHDOG
    # ================================================================

    def invalidate_joystick(self):
        self.last_joy_time = None
        self.deadman_active = False
        self.release_seen = False
        self.throttle_locked = True
        self.prev_speed = 0.0
        self.prev_shift = self.prev_gear_up = self.prev_gear_down = 1

    def watchdog_callback(self):

        if self.require_manual_enable and not self.manual_enable_fresh(time.monotonic()):
            self.reset_manual_state()
            return

        if not self.joystick_is_fresh():
            self.invalidate_joystick()
            if not self.require_manual_enable:
                self.publish_stop()

    # ================================================================
    # PUBLISH DRIVE
    # ================================================================

    def publish_drive(self, speed, steer):

        if self.require_manual_enable and self.joystick_is_fresh():
            self.manual_direction_pub.publish(UInt64MultiArray(data=[
                self.manual_generation, int(self.drive_mode == 'REVERSE'),
            ]))

        msg = AckermannDriveStamped()

        msg.header.stamp = (
            self.get_clock().now().to_msg()
        )

        msg.header.frame_id = 'base_link'

        msg.drive.speed = float(speed)

        msg.drive.steering_angle = float(steer)

        self.drive_pub.publish(msg)

    # ================================================================
    # PUBLISH STOP
    # ================================================================

    def publish_stop(self, steer=0.0):

        self.prev_speed = 0.0

        self.publish_drive(0.0, steer)


def main(args=None):

    rclpy.init(args=args)

    node = ThrottleMix()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        node.destroy_node()

        rclpy.shutdown()


if __name__ == '__main__':

    main()