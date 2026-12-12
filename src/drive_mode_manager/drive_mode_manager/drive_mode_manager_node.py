"""Exclusive command selection and neutral-only arming for switchable bringup."""

import json
import math
import secrets
import time

from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, Float64, String, UInt64, UInt64MultiArray


class DriveModeManager(Node):
    def __init__(self):
        super().__init__('drive_mode_manager')
        defaults = {
            'mode_toggle_button': 0, 'deadman_button': 4, 'throttle_axis': 4,
            'throttle_neutral_fraction': 0.05, 'stationary_speed_mps': 0.05,
            'stationary_hold_sec': 0.25, 'joy_max_age_sec': 0.15,
            'motor_state_max_age_sec': 0.15, 'odom_max_age_sec': 0.20,
            'selected_command_max_age_sec': 0.15, 'legacy_stop_max_age_sec': 0.20,
            'autonomous_brake_max_age_sec': 0.15, 'arm_cycle_max_sec': 0.45,
            'control_rate_hz': 50.0,
        }
        for name, default in defaults.items():
            value = self.declare_parameter(name, default).value
            if isinstance(default, int):
                valid = value >= 0
            elif name == 'throttle_neutral_fraction':
                valid = 0.0 <= value < 1.0
            else:
                valid = math.isfinite(value) and value > 0.0
            if not valid:
                raise ValueError(f'Invalid {name}')
            setattr(self, name, value)

        self.session = secrets.randbits(64) or 1
        self.heartbeat_sequence = 0
        self.require_v3_envelope = self.declare_parameter('require_v3_envelope', False).value
        self.v3_approval = None
        self.v3_approval_time = None
        self.v3_steering = 0.0
        if self.require_v3_envelope:
            self.intent_pub = self.create_publisher(String, '/drive_mode/forward_intent', 1)
            self.create_subscription(String, '/ttc/forward_envelope', self.on_v3_approval, 1)
        self.mode = 'MANUAL'
        self.manual_generation = time.monotonic_ns()
        self.phase = 'STARTUP'
        self.motor_state = ''
        self.motor_fault = None
        self.permission = None
        self.motor_time = self.fault_time = self.permission_time = None
        self.joy_time = self.odom_time = self.stationary_since = None
        self.command_time = self.brake_time = self.stop_time = None
        self.square = self.deadman = None
        self.throttle_neutral = False
        self.arm_start = None
        self.arm_motor_seen = False
        self.arm_challenge = 0
        self.arm_confirmed = False
        self.last_ready = False
        self.brake_active = False
        self.stop_latched = False
        self.command_sub = self.brake_sub = None
        self.reader_generation = 0
        self.longitudinal_speed = 0.0
        self.manual_direction_time = None
        self.manual_reverse = False
        self.reverse_context = (self.session, 1, 0)
        self.ttc_context_time = None
        self.context_pub = self.create_publisher(UInt64MultiArray, '/drive_mode/reverse_context', 1)

        self.command_pub = self.create_publisher(AckermannDriveStamped, '/ackermann_cmd', 1)
        self.brake_pub = self.create_publisher(Float64, '/brake/selected_requested_deceleration', 1)
        self.manual_pub = self.create_publisher(UInt64, '/drive_mode/manual_enabled', 1)
        self.ready_pub = self.create_publisher(Bool, '/drive_mode/arm_ready', 1)
        self.heartbeat_pub = self.create_publisher(UInt64MultiArray, '/drive_mode/heartbeat', 1)
        self.state_pub = self.create_publisher(String, '/drive_mode/state', 1)
        for kind, topic, callback in (
            (Joy, '/joy', self.on_joy),
            (Odometry, '/odom', self.on_odom),
            (String, '/motor_arbiter/state', self.on_motor),
            (String, '/motor_arbiter/fault', self.on_fault),
            (Bool, '/safety/drive_permitted', self.on_permission),
            (UInt64MultiArray, '/drive_mode/arm_challenge', self.on_challenge),
            (UInt64MultiArray, '/manual_drive/direction', self.on_manual_direction),
            (UInt64MultiArray, '/ttc/reverse_context_ack', self.on_ttc_context),
            (AckermannDriveStamped, '/safety/drive', self.on_stop),
        ):
            self.create_subscription(kind, topic, callback, 1)
        self.replace_readers()
        self.clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(1.0 / self.control_rate_hz, self.tick, clock=self.clock)

    @staticmethod
    def fresh(stamp, age, now):
        return stamp is not None and 0.0 <= now - stamp <= age

    def replace_readers(self):
        self.reader_generation += 1
        generation = self.reader_generation
        for subscription in (self.command_sub, self.brake_sub):
            if subscription is not None:
                self.destroy_subscription(subscription)
        topic = '/teleop' if self.mode == 'MANUAL' else '/drive'

        def command(message):
            if generation == self.reader_generation:
                self.on_command(message)

        def brake(message):
            if generation == self.reader_generation:
                self.on_brake(message)

        self.command_sub = self.create_subscription(AckermannDriveStamped, topic, command, 1)
        self.brake_sub = None
        if self.mode == 'AUTONOMOUS':
            self.brake_sub = self.create_subscription(
                Float64, '/brake/requested_deceleration', brake, 1
            )
        self.command_time = None

    def safe_disarmed(self, now):
        return (
            self.motor_state == 'DISARMED' and self.motor_fault == ''
            and self.permission is False
            and self.fresh(self.motor_time, self.motor_state_max_age_sec, now)
            and self.fresh(self.fault_time, self.motor_state_max_age_sec, now)
            and self.fresh(self.permission_time, self.motor_state_max_age_sec, now)
        )

    def stationary(self, now):
        return (
            self.fresh(self.odom_time, self.odom_max_age_sec, now)
            and self.stationary_since is not None
            and now - self.stationary_since >= self.stationary_hold_sec
        )

    def on_odom(self, message):
        now = time.monotonic()
        velocity = message.twist.twist.linear
        speed = math.hypot(velocity.x, velocity.y)
        if not math.isfinite(speed):
            self.odom_time = self.stationary_since = None
            return
        if not self.fresh(self.odom_time, self.odom_max_age_sec, now):
            self.stationary_since = None
        self.odom_time = now
        self.longitudinal_speed = velocity.x
        if speed > self.stationary_speed_mps:
            self.stationary_since = None
        elif self.stationary_since is None:
            self.stationary_since = now

    def on_joy(self, message):
        now = time.monotonic()
        if not self.fresh(self.joy_time, self.joy_max_age_sec, now):
            self.interrupt_joystick('joystick receipt timeout')
        if (
            len(message.buttons) <= max(self.mode_toggle_button, self.deadman_button)
            or len(message.axes) <= self.throttle_axis
            or any(button not in (0, 1) for button in message.buttons)
            or any(not math.isfinite(axis) or abs(axis) > 1.0 for axis in message.axes)
        ):
            self.interrupt_joystick('invalid joystick')
            return
        previous_deadman = self.deadman
        square = bool(message.buttons[self.mode_toggle_button])
        toggle = self.square is False and square
        self.square = square
        self.deadman = bool(message.buttons[self.deadman_button])
        self.joy_time = now
        self.throttle_neutral = (
            (1.0 - message.axes[self.throttle_axis]) / 2.0
            <= self.throttle_neutral_fraction
        )
        if not self.deadman and self.phase in ('ARMING', 'RUNNING'):
            self.phase = 'WAIT_RELEASE'
            self.last_ready = False
            self.ready_pub.publish(Bool(data=False))
            self.replace_readers()
            self.clear_brake()
        if toggle and self.deadman and previous_deadman is not True:
            self.inhibit('Square and L1 pressed together')
            return
        if toggle:
            if (
                not self.deadman and self.throttle_neutral and self.stationary(now)
                and self.safe_disarmed(now) and self.phase != 'SWITCHING'
                and not self.legacy_stop(now)
            ):
                self.mode = 'AUTONOMOUS' if self.mode == 'MANUAL' else 'MANUAL'
                self.phase = 'SWITCHING'
                self.last_ready = False
                self.ready_pub.publish(Bool(data=False))
                self.manual_generation = time.monotonic_ns()
                self.manual_direction_time = None
                self.manual_pub.publish(UInt64(data=0))
                self.clear_brake()
                self.replace_readers()
                return
        if self.phase in ('STARTUP', 'WAIT_RELEASE', 'SWITCHING', 'INHIBITED'):
            if not self.deadman and self.safe_disarmed(now) and not self.legacy_stop(now):
                if self.phase == 'INHIBITED':
                    self.clear_brake()
                    self.replace_readers()
                self.stop_latched = False
                self.phase = 'DISARMED'
        if previous_deadman is False and self.deadman:
            if self.phase == 'READY' and self.last_ready and self.throttle_neutral:
                self.phase = 'ARMING'
                self.arm_start = now
                self.arm_motor_seen = False
                self.arm_confirmed = False
                self.arm_challenge = 0
            elif self.phase != 'RUNNING':
                self.inhibit('L1 pressed before ready')

    def on_motor(self, message):
        now = time.monotonic()
        self.motor_state = message.data
        self.motor_time = now
        if message.data == 'FAULT':
            self.inhibit('motor fault')
        elif self.phase == 'ARMING':
            if message.data == 'ARMING':
                self.arm_motor_seen = True
            elif message.data == 'DRIVE' and self.arm_confirmed and self.deadman:
                self.phase = 'RUNNING'
                self.replace_readers()
                # A fresh post-admission callback is required before sending propulsion.
                self.command_time = now
        elif self.phase == 'RUNNING' and message.data == 'DISARMED':
            self.inhibit('motor disarmed')

    def on_fault(self, message):
        self.motor_fault = message.data
        self.fault_time = time.monotonic()
        if self.motor_fault:
            self.inhibit('motor fault')

    def on_challenge(self, message):
        if (
            self.phase == 'ARMING' and len(message.data) == 2
            and message.data[0] == self.session
        ):
            self.arm_challenge = message.data[1]

    def on_permission(self, message):
        self.permission = message.data
        self.permission_time = time.monotonic()

    def legacy_stop(self, now):
        return self.fresh(self.stop_time, self.legacy_stop_max_age_sec, now)

    def on_stop(self, message):
        if message.drive.speed == 0.0:
            self.stop_time = time.monotonic()
            self.stop_latched = True
            self.inhibit('legacy stop request', stop=True)

    def clear_brake(self):
        self.brake_active = False
        self.brake_time = None
        self.brake_pub.publish(Float64(data=0.0))

    def on_brake(self, message):
        now = time.monotonic()
        if self.mode != 'AUTONOMOUS' or self.phase != 'RUNNING':
            return
        if self.brake_active and not self.fresh(
            self.brake_time, self.autonomous_brake_max_age_sec, now
        ):
            self.inhibit('active autonomous brake stream expired', stop=True)
            return
        if not math.isfinite(message.data) or message.data < 0.0:
            self.inhibit('invalid autonomous deceleration', stop=True)
            return
        self.brake_active = message.data > 0.0
        self.brake_time = now
        self.brake_pub.publish(message)

    def interrupt_joystick(self, reason):
        had_valid_joy = self.joy_time is not None
        self.joy_time = self.square = self.deadman = None
        self.last_ready = False
        if had_valid_joy:
            self.inhibit(reason, stop=self.phase in ('ARMING', 'RUNNING'))

    def publish_heartbeat(self, ready, stop, confirmation=0):
        self.heartbeat_sequence += 1
        self.heartbeat_pub.publish(UInt64MultiArray(data=[
            self.session, self.heartbeat_sequence, int(ready), int(stop), confirmation,
        ]))

    def inhibit(self, reason, stop=False):
        if self.phase != 'INHIBITED':
            self.get_logger().warning(f'{self.mode} inhibited: {reason}')
            self.ready_pub.publish(Bool(data=False))
        self.phase = 'INHIBITED'
        self.last_ready = False
        if stop:
            self.stop_latched = True
            self.publish_heartbeat(False, True)

    def on_manual_direction(self, message):
        if (
            self.mode == 'MANUAL' and len(message.data) == 2
            and message.data[0] == self.manual_generation and message.data[1] in (0, 1)
        ):
            self.manual_reverse = bool(message.data[1])
            self.manual_direction_time = time.monotonic()
            self.update_reverse_context(self.manual_direction_time)

    def on_ttc_context(self, message):
        if tuple(message.data) == self.reverse_context:
            self.ttc_context_time = time.monotonic()

    def update_reverse_context(self, now):
        reverse = (
            self.mode == 'MANUAL' and self.manual_reverse
            and self.fresh(self.manual_direction_time, self.selected_command_max_age_sec, now)
            and self.fresh(self.odom_time, self.odom_max_age_sec, now)
            and self.fresh(self.joy_time, self.joy_max_age_sec, now)
            and self.longitudinal_speed <= self.stationary_speed_mps
            and self.motor_fault == ''
        )
        if reverse != bool(self.reverse_context[2]):
            self.reverse_context = (self.session, self.reverse_context[1] + 1, int(reverse))
            self.ttc_context_time = None
            self.context_pub.publish(UInt64MultiArray(data=self.reverse_context))
        return reverse

    def direction_permits_speed(self, speed, now):
        reverse = self.update_reverse_context(now)
        if self.mode == 'MANUAL' and not self.fresh(
            self.manual_direction_time, self.selected_command_max_age_sec, now
        ):
            return False
        if not self.fresh(self.ttc_context_time, self.selected_command_max_age_sec, now):
            return False
        if speed < 0.0:
            return self.mode == 'MANUAL' and reverse and speed >= -1.0
        return (
            not reverse and (self.mode != 'MANUAL' or not self.manual_reverse)
            and self.longitudinal_speed >= -self.stationary_speed_mps
        )

    def v3_key(self):
        cycle = self.arm_challenge if self.phase == 'RUNNING' else 0
        return [*self.reverse_context, cycle]

    def publish_v3_intent(self, speed, steering):
        self.intent_pub.publish(String(data=json.dumps([
            self.v3_key(), max(0., speed), steering,
        ])))

    def on_v3_approval(self, message):
        try:
            key, speed, steering = json.loads(message.data)
            if (
                key == self.v3_key() and math.isfinite(speed) and speed >= 0
                and math.isfinite(steering)
            ):
                self.v3_approval = (key, speed, steering)
                self.v3_approval_time = time.monotonic()
                return
        except (ValueError, TypeError, OverflowError):
            pass
        self.v3_approval = None

    def v3_allows(self, speed, steering, now):
        if not self.require_v3_envelope or self.reverse_context[2]:
            return True
        return (
            self.v3_approval is not None
            and self.fresh(self.v3_approval_time, self.selected_command_max_age_sec, now)
            and self.v3_approval[0] == self.v3_key()
            and 0.0 <= speed <= self.v3_approval[1]
            and steering == self.v3_approval[2]
        )

    def on_command(self, message):
        now = time.monotonic()
        previous = self.command_time
        if self.phase == 'RUNNING' and not self.fresh(
            previous, self.selected_command_max_age_sec, now
        ):
            self.inhibit('selected command expired')
            return
        drive = message.drive
        if not all(math.isfinite(value) for value in (
            drive.speed, drive.steering_angle, drive.steering_angle_velocity,
            drive.acceleration, drive.jerk,
        )):
            self.command_time = None
            if self.phase in ('ARMING', 'RUNNING'):
                self.inhibit('invalid selected command')
            return
        self.command_time = now
        if self.phase != 'RUNNING' or not self.operating_inputs(now):
            return
        if self.brake_active and not self.fresh(
            self.brake_time, self.autonomous_brake_max_age_sec, now
        ):
            self.inhibit('active autonomous brake stream expired', stop=True)
            return
        if self.require_v3_envelope:
            self.update_reverse_context(now)
            self.publish_v3_intent(drive.speed, drive.steering_angle)
            if self.v3_allows(max(0., drive.speed), drive.steering_angle, now):
                self.v3_steering = drive.steering_angle
            else:
                drive.speed = 0.0
                drive.steering_angle = self.v3_steering
        if self.brake_active or (drive.speed and not self.direction_permits_speed(drive.speed, now)):
            drive.speed = 0.0
        self.command_pub.publish(message)

    def operating_inputs(self, now):
        return (
            self.deadman is True and self.motor_fault == ''
            and self.fresh(self.joy_time, self.joy_max_age_sec, now)
            and self.fresh(self.motor_time, self.motor_state_max_age_sec, now)
            and self.fresh(self.fault_time, self.motor_state_max_age_sec, now)
            and self.fresh(self.odom_time, self.odom_max_age_sec, now)
            and not self.legacy_stop(now) and not self.stop_latched
        )

    def publish_neutral(self):
        message = AckermannDriveStamped()
        message.header.frame_id = 'base_link'
        message.header.stamp = self.get_clock().now().to_msg()
        self.command_pub.publish(message)
        if self.require_v3_envelope:
            self.v3_steering = 0.0

    def tick(self):
        now = time.monotonic()
        if self.joy_time is not None and not self.fresh(self.joy_time, self.joy_max_age_sec, now):
            self.interrupt_joystick('joystick receipt timeout')
        if self.require_v3_envelope and self.phase != 'RUNNING':
            self.update_reverse_context(now)
            self.publish_v3_intent(0.0, 0.0)
        command_fresh = self.fresh(self.command_time, self.selected_command_max_age_sec, now)
        if self.phase == 'RUNNING':
            if self.brake_active and not self.fresh(
                self.brake_time, self.autonomous_brake_max_age_sec, now
            ):
                self.inhibit('active autonomous brake stream expired', stop=True)
            elif not command_fresh or not self.operating_inputs(now):
                self.inhibit('selected source or operating input lost')
        ready = False
        if self.phase == 'ARMING':
            ready = (
                self.operating_inputs(now) and self.throttle_neutral and command_fresh
                and now - self.arm_start <= self.arm_cycle_max_sec
            )
            if ready:
                self.publish_neutral()
            else:
                self.inhibit('arming prerequisite lost')
        elif (
            self.phase == 'READY' and self.last_ready and self.deadman is False
            and self.motor_state in ('DISARMED', 'ARMING') and self.permission is True
            and self.motor_fault == '' and command_fresh and self.throttle_neutral
            and self.fresh(self.joy_time, self.joy_max_age_sec, now)
            and self.fresh(self.motor_time, self.motor_state_max_age_sec, now)
            and self.fresh(self.fault_time, self.motor_state_max_age_sec, now)
            and self.fresh(self.permission_time, self.motor_state_max_age_sec, now)
            and self.stationary(now) and not self.stop_latched and not self.legacy_stop(now)
        ):
            # Permission can arrive before this executor takes the same L1 frame.
            # Preserve pre-arm readiness, but do not confirm before validating L1 locally.
            ready = True
        elif self.phase in ('STARTUP', 'DISARMED', 'READY', 'SWITCHING', 'WAIT_RELEASE'):
            if (
                self.deadman is False and self.safe_disarmed(now)
                and self.fresh(self.joy_time, self.joy_max_age_sec, now)
                and not self.legacy_stop(now)
            ):
                # This zero-speed message also initializes steering before odometry exists.
                self.publish_neutral()
                if self.phase in ('DISARMED', 'READY'):
                    ready = (
                        command_fresh and self.throttle_neutral and self.stationary(now)
                        and not self.stop_latched
                    )
                    self.phase = 'READY' if ready else 'DISARMED'
        ready = ready and (self.phase == 'RUNNING' or self.v3_allows(0.0, 0.0, now))
        self.last_ready = ready
        self.ready_pub.publish(Bool(data=ready))
        confirm = self.arm_challenge if ready and self.phase == 'ARMING' and self.arm_motor_seen else 0
        if confirm:
            self.arm_confirmed = True
        self.publish_heartbeat(ready, self.stop_latched or self.legacy_stop(now), confirm)
        manual_enabled = self.mode == 'MANUAL' and self.phase != 'SWITCHING'
        self.manual_pub.publish(UInt64(data=self.manual_generation if manual_enabled else 0))
        self.update_reverse_context(now)
        self.context_pub.publish(UInt64MultiArray(data=self.reverse_context))
        self.state_pub.publish(String(data=f'{self.mode}:{self.phase}'))


def main(args=None):
    rclpy.init(args=args)
    node = DriveModeManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
