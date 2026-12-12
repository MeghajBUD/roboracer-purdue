"""Targeted callback-order regressions with real ROS nodes and no hardware."""

import os
import time
from unittest.mock import Mock

from ackermann_msgs.msg import AckermannDriveStamped
from drive_mode_manager.drive_mode_manager_node import DriveModeManager
from motor_arbiter.motor_arbiter_node import MotorArbiter
import pytest
import rclpy
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, String, UInt64MultiArray

pytestmark = pytest.mark.skipif(
    os.getenv('F1TENTH_SOFTWARE_TEST') != '1'
    or os.getenv('ROS_LOCALHOST_ONLY') != '1'
    or os.getenv('ROS_DOMAIN_ID') != '181',
    reason='Requires dedicated localhost-only software test domain 181',
)


@pytest.fixture
def motor():
    rclpy.init(args=['--ros-args', '-p', 'require_mode_manager:=true'])
    node = MotorArbiter()
    yield node
    node.destroy_node()
    rclpy.shutdown()


def heartbeat(motor, session=1, ready=True, confirmation=0, stop=False, sequence=None):
    if sequence is None:
        sequence = motor.mode_sequence + 1
    motor.mode_heartbeat_callback(UInt64MultiArray(
        data=[session, sequence, int(ready), int(stop), confirmation]
    ))


def release(motor):
    motor.permission_callback(Bool(data=False))


def press(motor):
    motor.permission_callback(Bool(data=True))


def test_readiness_is_checked_at_edge_and_during_settle(motor):
    release(motor)
    press(motor)
    assert not motor.arm_requested
    heartbeat(motor)
    press(motor)
    assert not motor.arm_requested and motor.mode_session is None

    release(motor)
    heartbeat(motor)
    motor.mode_stop_time -= 2
    press(motor)
    assert not motor.arm_requested
    release(motor)
    heartbeat(motor)
    press(motor)
    assert motor.arm_requested
    heartbeat(motor, confirmation=motor.arm_challenge - 1)
    assert motor.mode_confirm_time is None
    heartbeat(motor, confirmation=motor.arm_challenge)
    assert motor.mode_confirm_time is not None
    heartbeat(motor, ready=False)
    assert not motor.arm_requested
    heartbeat(motor)
    press(motor)
    assert not motor.arm_requested


def test_confirmation_expires_during_arm_settling(motor):
    release(motor)
    heartbeat(motor)
    press(motor)
    heartbeat(motor, confirmation=motor.arm_challenge)
    motor.evaluate_arming(time.monotonic(), True, True, True, 0.0)
    assert motor.arm_ready_since is not None
    motor.arm_ready_since -= motor.arm_settle_time
    motor.mode_confirm_time -= motor.mode_manager_timeout + 0.01
    motor.evaluate_arming(time.monotonic(), True, True, True, 0.0)
    assert motor.arm_requested and not motor.armed and motor.arm_ready_since is None


@pytest.mark.parametrize('state', ['DISARMED', 'ARMING', 'DRIVE', 'BRAKE'])
def test_rapid_manager_session_replacement(motor, state):
    old = DriveModeManager()
    new = DriveModeManager()
    try:
        assert old.session != new.session
        release(motor)
        heartbeat(motor, session=old.session)
        assert motor.mode_session == old.session
        if state != 'DISARMED':
            press(motor)
            heartbeat(motor, session=old.session, confirmation=motor.arm_challenge)
        if state in ('DRIVE', 'BRAKE'):
            motor.arm_requested = False
            motor.armed = True
        motor.state = state
        challenge = motor.arm_challenge
        assert motor.mode_manager_healthy()
        heartbeat(motor, session=new.session, ready=False, sequence=1)
        assert motor.mode_session is None
        assert old.session in motor.retired_mode_sessions
        assert motor.fault_latched == (state != 'DISARMED')
        if motor.fault_latched:
            assert motor.fault_reason == 'Drive mode manager session changed'
        assert not motor.armed and not motor.arm_requested
        heartbeat(motor, session=old.session, confirmation=challenge, sequence=100)
        assert motor.mode_session is None and motor.mode_confirm_time is None

        release(motor)
        heartbeat(motor, session=new.session, sequence=2)
        if state == 'DISARMED':
            assert motor.mode_session == new.session
            assert not motor.arm_requested
            press(motor)
            assert motor.arm_requested
            heartbeat(motor, session=old.session, confirmation=motor.arm_challenge, sequence=101)
            assert motor.mode_confirm_time is None
        else:
            assert motor.mode_session is None and motor.fault_latched
            press(motor)
            assert not motor.arm_requested
    finally:
        old.destroy_node()
        new.destroy_node()


def test_old_drive_state_and_cached_command_cannot_authorize():
    rclpy.init()
    manager = DriveModeManager()
    try:
        publisher = manager.command_pub
        manager.command_pub = Mock()
        manager.phase = 'ARMING'
        manager.deadman = True
        manager.command_time = manager.motor_time = manager.joy_time = manager.odom_time = (
            manager.fault_time
        ) = time.monotonic()
        manager.motor_fault = ''
        command = AckermannDriveStamped()
        command.drive.speed = 1.0
        manager.on_motor(String(data='DRIVE'))
        manager.on_command(command)
        assert manager.phase == 'ARMING'
        manager.command_pub.publish.assert_not_called()

        manager.on_motor(String(data='ARMING'))
        manager.on_motor(String(data='DRIVE'))
        assert manager.phase == 'ARMING'
        manager.arm_confirmed = True
        manager.on_motor(String(data='BRAKE'))
        manager.on_motor(String(data='DRIVE'))
        assert manager.phase == 'RUNNING'
        manager.command_pub.publish.assert_not_called()
        manager.on_command(command)
        manager.command_pub.publish.assert_called_once()
        manager.command_pub = publisher
    finally:
        manager.destroy_node()
        rclpy.shutdown()


def test_manager_heartbeat_timeout_with_fresh_raw_speed(motor):
    brake_publisher = motor.brake_pub
    speed_publisher = motor.speed_pub
    motor.brake_pub = Mock()
    motor.speed_pub = Mock()
    try:
        now = time.monotonic()
        motor.armed = True
        motor.drive_permitted = True
        motor.last_permission_time = now
        motor.last_speed_time = now
        motor.mode_session = 1
        motor.mode_stop = False
        motor.mode_stop_time = now - 1.0
        motor.control_loop()
        assert motor.fault_latched
        assert motor.state == 'FAULT'
        assert motor.fault_reason == 'Drive mode manager stop or heartbeat timeout'
        assert motor.brake_pub.publish.call_args.args[0].data == 30.0
        motor.speed_pub.publish.assert_not_called()
    finally:
        motor.brake_pub = brake_publisher
        motor.speed_pub = speed_publisher


@pytest.fixture
def manager():
    rclpy.init()
    node = DriveModeManager()
    yield node
    node.destroy_node()
    rclpy.shutdown()


def joy(deadman=0, square=0):
    return Joy(axes=[0., 0., 0., 1., 1.], buttons=[square, 0, 0, 0, deadman])


def qualify_disarmed(manager):
    now = time.monotonic()
    manager.motor_state = 'DISARMED'
    manager.motor_fault = ''
    manager.permission = False
    manager.motor_time = manager.fault_time = manager.permission_time = manager.odom_time = now
    manager.stationary_since = now - manager.stationary_hold_sec - 0.01


@pytest.mark.parametrize('during_callback', [True, False])
@pytest.mark.parametrize('held', ['L1', 'Square'])
def test_joystick_timeout_and_held_reconnect(manager, during_callback, held):
    qualify_disarmed(manager)
    manager.on_joy(joy())
    manager.phase = 'RUNNING'
    manager.deadman = True
    manager.joy_time -= manager.joy_max_age_sec + 0.01
    if not during_callback:
        manager.tick()
        assert manager.joy_time is None
    frame = joy(deadman=int(held == 'L1'), square=int(held == 'Square'))
    manager.on_joy(frame)
    manager.on_joy(frame)
    assert manager.mode == 'MANUAL'
    assert manager.phase not in ('ARMING', 'RUNNING') and not manager.last_ready
    if held == 'L1':
        manager.on_joy(joy())
        assert manager.phase == 'DISARMED'
        manager.command_time = time.monotonic()
        manager.tick()
        manager.on_joy(joy(deadman=1))
        assert manager.phase == 'ARMING'
    else:
        manager.on_joy(joy())
        manager.on_joy(joy(square=1))
        assert manager.mode == 'AUTONOMOUS'


def test_joystick_malformed_simultaneous_and_normal_jitter(manager):
    qualify_disarmed(manager)
    manager.on_joy(joy())
    manager.phase, manager.last_ready = 'READY', True
    manager.on_joy(joy(deadman=1, square=1))
    assert manager.phase == 'INHIBITED' and manager.mode == 'MANUAL'
    manager.on_joy(joy())
    manager.phase, manager.last_ready = 'READY', True
    manager.on_joy(Joy())
    manager.on_joy(joy(deadman=1))
    assert manager.phase == 'INHIBITED' and not manager.last_ready
    manager.on_joy(joy())
    for delay in (0.02, 0.07, 0.10):
        manager.joy_time = time.monotonic() - delay
        manager.on_joy(joy())
        assert manager.phase == 'DISARMED' and manager.deadman is False
    manager.command_time = time.monotonic()
    manager.tick()
    manager.on_joy(joy(deadman=1))
    assert manager.phase == 'ARMING'


@pytest.mark.parametrize('transition', ['switch', 'arm'])
def test_delayed_callbacks_from_retired_command_reader(manager, transition):
    qualify_disarmed(manager)
    manager.on_joy(joy())
    publisher = manager.command_pub
    manager.command_pub = Mock()
    old_callback = manager.command_sub.callback
    if transition == 'switch':
        manager.on_joy(joy(square=1))
        assert manager.mode == 'AUTONOMOUS'
        manager.phase = 'RUNNING'
    else:
        manager.phase = 'ARMING'
        manager.deadman = True
        manager.arm_confirmed = True
        manager.on_motor(String(data='DRIVE'))
        assert manager.phase == 'RUNNING'
    manager.deadman = True
    manager.command_time = time.monotonic()
    manager.manual_direction_time = manager.command_time
    manager.ttc_context_time = manager.command_time
    old = AckermannDriveStamped()
    old.drive.speed = 99.0
    old_callback(old)
    manager.command_pub.publish.assert_not_called()
    new = AckermannDriveStamped()
    new.drive.speed = 1.0
    manager.command_sub.callback(new)
    manager.command_pub.publish.assert_called_once_with(new)
    assert new.drive.speed == 1.0
    manager.command_pub = publisher


def test_expired_heartbeat_cannot_be_hidden_by_late_callback(motor):
    release(motor)
    heartbeat(motor)
    motor.armed = True
    motor.mode_stop_time -= motor.mode_manager_timeout + 0.01
    heartbeat(motor)
    assert motor.fault_latched and not motor.armed
    assert motor.fault_reason == 'Drive mode manager stop or heartbeat timeout'


@pytest.mark.parametrize('node_type', ['joy_safety', 'throttle_mix'])
def test_joystick_consumers_require_release_after_delayed_callback(node_type):
    from f1tenth_stack.throttle_mix import ThrottleMix
    from joy_safety.joy_safety_node import JoySafety

    rclpy.init()
    node = JoySafety() if node_type == 'joy_safety' else ThrottleMix()
    try:
        def assert_permitted(expected):
            permitted = (
                node.drive_permitted if node_type == 'joy_safety' else node.deadman_active
            )
            assert permitted is expected

        def frame(deadman):
            return Joy(
                axes=[0., 0., 0., 1., 1., 0.],
                buttons=[0, 0, 0, 0, deadman, 0, 0],
            )

        node.joy_callback(frame(0))
        node.joy_callback(frame(1))
        assert_permitted(True)
        node.last_joy_time -= node.joy_timeout_sec + 0.01
        node.joy_callback(frame(1))
        assert_permitted(False)
        node.joy_callback(frame(1))
        assert_permitted(False)
        node.joy_callback(frame(0))
        node.joy_callback(frame(1))
        assert_permitted(True)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_delayed_reverse_reader_and_stale_direction_ack_cannot_move(manager):
    qualify_disarmed(manager)
    manager.on_joy(joy())
    manager.phase = 'ARMING'
    manager.deadman = True
    manager.arm_confirmed = True
    manager.on_manual_direction(UInt64MultiArray(data=[manager.manual_generation, 1]))
    reverse_context = manager.reverse_context
    manager.on_ttc_context(UInt64MultiArray(data=reverse_context))
    retired = manager.command_sub.callback
    publisher = manager.command_pub
    manager.command_pub = Mock()
    manager.on_motor(String(data='DRIVE'))
    negative = AckermannDriveStamped()
    negative.drive.speed = -0.8
    retired(negative)
    manager.command_pub.publish.assert_not_called()
    manager.command_sub.callback(negative)
    assert negative.drive.speed == -0.8

    manager.on_manual_direction(UInt64MultiArray(data=[manager.manual_generation, 0]))
    manager.on_ttc_context(UInt64MultiArray(data=reverse_context))
    forward = AckermannDriveStamped()
    forward.drive.speed = 0.8
    manager.command_sub.callback(forward)
    assert forward.drive.speed == 0.0
    manager.on_ttc_context(UInt64MultiArray(data=manager.reverse_context))
    forward.drive.speed = 0.8
    manager.command_sub.callback(forward)
    assert forward.drive.speed == 0.8
    manager.command_pub = publisher
