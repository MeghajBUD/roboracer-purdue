"""Exercise installed ROS nodes with no VESC, LiDAR, or joystick drivers."""

import importlib.util
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

from ackermann_msgs.msg import AckermannDriveStamped
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
import pytest
import rclpy
from sensor_msgs.msg import Joy, LaserScan
from std_msgs.msg import Bool, Float64, Header, Int32, String
from std_srvs.srv import Trigger
from vesc_msgs.msg import VescStateStamped

pytestmark = pytest.mark.skipif(
    os.getenv('F1TENTH_SOFTWARE_TEST') != '1'
    or os.getenv('ROS_LOCALHOST_ONLY') != '1'
    or os.getenv('ROS_DOMAIN_ID') != '181',
    reason='Requires the dedicated localhost-only test domain 181',
)


class Rig:
    def __init__(self, mode, directory, v3=False):
        self.processes = []
        self.directory = directory
        self.node = rclpy.create_node('drive_mode_software_test')
        self.start('bringup', [
            'ros2', 'launch', 'f1tenth_stack', 'bringup_launch.py',
            f'driving_mode:={mode}', 'enable_hardware:=false',
            'enable_lidar:=false', 'enable_joystick:=false',
            f'ttc_v3_simulation:={str(v3).lower()}',
        ])
        self.joy = Joy(axes=[0., 0., 0., 1., 1., 0.], buttons=[0] * 16)
        self.velocity = 0.0
        self.scan = LaserScan(
            angle_min=-2.35, angle_max=2.35, angle_increment=0.01,
            range_min=0.06, range_max=20., ranges=[8.] * 471,
        )
        if v3:
            step = math.pi / 720
            self.scan = LaserScan(
                header=Header(frame_id='laser'), angle_min=-math.pi,
                angle_max=math.pi - step, angle_increment=step,
                range_min=.06, range_max=20., ranges=[15.] * 1440,
            )
        self.send_odom = self.send_scan = self.send_auto = True
        self.decel = None
        self.auto_speed = 0.25
        self.auto_steering = 0.0
        self.send_joy = True
        self.other_speed = None
        self.echo_servo = v3
        self.send_telemetry = False
        self.values = {}
        self.history = {}
        for topic, kind in (
            ('/drive_mode/state', String), ('/drive_mode/arm_ready', Bool),
            ('/motor_arbiter/state', String), ('/motor_arbiter/fault', String),
            ('/commands/motor/speed', Float64), ('/commands/motor/brake', Float64),
            ('/commands/servo/position', Float64), ('/odom', Odometry),
            ('/brake/selected_requested_deceleration', Float64),
            ('/safety/brake_arbiter_healthy', Bool), ('/current_gear', Int32),
            ('/manual_drive/reverse_selected', Bool), ('/brake/manual/current', Float64),
            ('/ttc/state', String), ('/ttc/active', Bool),
            ('/ttc/v3/diagnostics', String), ('/brake/ttc/current', Float64),
            ('/brake/active_source', String),
            ('/brake/deadman/current', Float64),
        ):
            self.monitor(topic, kind)
        self.publishers = {
            topic: self.node.create_publisher(kind, topic, 1)
            for topic, kind in (
                ('/joy', Joy), ('/odom', Odometry), ('/scan', LaserScan),
                ('/drive', AckermannDriveStamped), ('/safety/drive', AckermannDriveStamped),
                ('/teleop', AckermannDriveStamped),
                ('/brake/requested_deceleration', Float64),
                ('/sensors/core', VescStateStamped), ('/sensors/servo_position_command', Float64),
            )
        }
        self.reset_client = self.node.create_client(Trigger, '/motor_arbiter/reset_fault')
        self.node.create_timer(0.02, self.feed)

    def start(self, label, command):
        with (self.directory / f'{label}.log').open('w') as logfile:
            self.processes.append(subprocess.Popen(
                command, stdout=logfile, stderr=subprocess.STDOUT, start_new_session=True,
            ))

    def close(self):
        for process in reversed(self.processes):
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(10)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait(5)
        self.node.destroy_node()

    def stop_node(self, executable):
        suffix = f'/lib/{executable}'.encode()
        for entry in Path('/proc').iterdir():
            if not entry.name.isdigit():
                continue
            try:
                args = (entry / 'cmdline').read_bytes().split(b'\0')
                env = (entry / 'environ').read_bytes().split(b'\0')
            except OSError:
                continue
            if (
                any(arg.endswith(suffix) for arg in args)
                and b'ROS_DOMAIN_ID=181' in env and b'F1TENTH_SOFTWARE_TEST=1' in env
            ):
                os.kill(int(entry.name), signal.SIGTERM)
                return
        pytest.fail(f'Isolated node not found: {executable}')

    def monitor(self, topic, kind):
        def receive(message):
            value = getattr(message, 'data', True)
            self.values[topic] = value
            self.history.setdefault(topic, []).append(value)

        self.node.create_subscription(kind, topic, receive, 10)

    def feed(self):
        if self.send_joy:
            self.publishers['/joy'].publish(self.joy)
        if self.send_odom:
            odom = Odometry()
            odom.twist.twist.linear.x = self.velocity
            self.publishers['/odom'].publish(odom)
        if self.send_scan:
            self.publishers['/scan'].publish(self.scan)
        if self.send_auto:
            command = AckermannDriveStamped()
            command.drive.speed = self.auto_speed
            command.drive.steering_angle = self.auto_steering
            self.publishers['/drive'].publish(command)
        if self.other_speed is not None:
            command = AckermannDriveStamped()
            command.drive.speed = self.other_speed
            self.publishers['/teleop'].publish(command)
        if self.decel is not None:
            self.publishers['/brake/requested_deceleration'].publish(Float64(data=self.decel))
        if self.send_telemetry:
            telemetry = VescStateStamped()
            telemetry.header.stamp = self.node.get_clock().now().to_msg()
            self.publishers['/sensors/core'].publish(telemetry)
        if self.echo_servo and '/commands/servo/position' in self.values:
            self.publishers['/sensors/servo_position_command'].publish(
                Float64(data=self.values['/commands/servo/position'])
            )

    def until(self, check, timeout=5.0):
        deadline = time.monotonic() + timeout
        while not check():
            if time.monotonic() >= deadline:
                pytest.fail(f'Timed out. Latest messages: {self.values}')
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def expect(self, topic, value, timeout=5.0):
        self.until(lambda: self.values.get(topic) == value, timeout)

    def wait(self, seconds):
        deadline = time.monotonic() + seconds
        self.until(lambda: time.monotonic() >= deadline, seconds + 1.0)

    def ready(self, mode):
        stable_since = None

        def stable():
            nonlocal stable_since
            if (
                self.values.get('/drive_mode/state') != f'{mode}:READY'
                or self.values.get('/safety/brake_arbiter_healthy') is not True
                or self.values.get('/motor_arbiter/state') != 'DISARMED'
                or self.values.get('/brake/deadman/current') != 30.0
            ):
                stable_since = None
                return False
            now = time.monotonic()
            if stable_since is None:
                stable_since = now
            return now - stable_since >= 0.22

        self.until(stable, 15.0)

    def toggle(self):
        self.joy.buttons[0] = 1
        self.wait(0.18)
        self.joy.buttons[0] = 0
        self.wait(0.13)

    def arm(self, mode):
        for attempt in range(3):
            self.ready(mode)
            log = self.directory / 'bringup.log'
            offset = log.stat().st_size
            self.joy.buttons[4] = 1
            deadline = time.monotonic() + 1.0
            while time.monotonic() < deadline:
                rclpy.spin_once(self.node, timeout_sec=0.02)
                assert self.values.get('/motor_arbiter/state') != 'FAULT', self.values
                if (
                    self.values.get('/drive_mode/state') == f'{mode}:RUNNING'
                    and self.values.get('/motor_arbiter/state') == 'DRIVE'
                ):
                    with log.open() as output:
                        output.seek(offset)
                        decisions = output.read()
                    assert (
                        decisions.index('DISARMED -> ARMING')
                        < decisions.index('ARMING -> BRAKE')
                        < decisions.index('BRAKE -> DRIVE')
                    )
                    return
            assert self.values.get('/motor_arbiter/state') == 'DISARMED', self.values
            # Retry only after a rejected attempt, using a deliberate new L1 edge.
            self.release()
        pytest.fail(f'{mode} did not arm after {attempt + 1} deliberate presses')

    def release(self):
        self.joy.buttons[4] = 0
        self.joy.axes[4] = 1.0
        self.expect('/brake/deadman/current', 30.0)
        self.wait(0.15)

    def reset(self):
        self.release()
        future = self.reset_client.call_async(Trigger.Request())
        self.until(future.done)
        assert future.result().success, future.result().message
        self.expect('/motor_arbiter/state', 'DISARMED')


@pytest.fixture
def make_rig(tmp_path):
    rclpy.init()
    rigs = []

    def make(mode='switchable', v3=False):
        rig = Rig(mode, tmp_path, v3=v3)
        rigs.append(rig)
        return rig

    yield make
    for rig in rigs:
        rig.close()
    rclpy.shutdown()


def test_startup_steering_before_odom(make_rig):
    rig = make_rig()
    rig.send_odom = False
    config = Path(get_package_share_directory('f1tenth_stack')) / 'config/vesc.yaml'
    rig.start('odometry', [
        'ros2', 'run', 'vesc_ackermann', 'vesc_to_odom_node',
        '--ros-args', '--params-file', str(config),
    ])
    rig.send_telemetry = True
    rig.expect('/commands/servo/position', 0.495, 15.0)
    rig.wait(0.25)
    assert '/odom' not in rig.values
    assert rig.values['/motor_arbiter/state'] == 'DISARMED'
    assert rig.values['/drive_mode/arm_ready'] is False
    assert not rig.history.get('/commands/motor/speed')
    rig.echo_servo = True
    rig.until(lambda: '/odom' in rig.values)
    rig.ready('MANUAL')


def test_mode_switch_and_brakes(make_rig):
    rig = make_rig()
    rig.ready('MANUAL')
    rig.decel = 3.0
    for case in ('moving', 'stale odom', 'throttle', 'simultaneous'):
        rig.velocity = 0.2 if case == 'moving' else 0.0
        rig.send_odom = case != 'stale odom'
        rig.joy.axes[4] = 0.0 if case == 'throttle' else 1.0
        rig.wait(0.35)
        start = len(rig.history['/motor_arbiter/state'])
        if case == 'simultaneous':
            rig.joy.buttons[4] = 1
        rig.toggle()
        assert rig.values['/drive_mode/state'].startswith('MANUAL:'), case
        assert not {'DRIVE', 'BRAKE', 'FAULT'} & set(rig.history['/motor_arbiter/state'][start:])
        rig.velocity = 0.0
        rig.send_odom = True
        rig.joy.axes[4] = 1.0
        rig.release()
        rig.ready('MANUAL')

    rig.arm('MANUAL')
    assert rig.values['/commands/motor/speed'] == 0.0
    assert rig.values.get('/brake/selected_requested_deceleration', 0.0) == 0.0
    rig.joy.buttons[3] = 1
    rig.expect('/current_gear', 2)
    rig.joy.buttons[3] = 0
    rig.joy.buttons[5] = 1
    rig.expect('/manual_drive/reverse_selected', True)
    rig.joy.buttons[5] = 0
    rig.joy.axes[3] = -1.0
    rig.expect('/brake/manual/current', 30.0)
    rig.expect('/motor_arbiter/state', 'BRAKE')
    rig.expect('/commands/motor/brake', 30.0)
    rig.joy.axes[3] = 1.0
    rig.release()
    rig.expect('/motor_arbiter/state', 'DISARMED')

    rig.send_auto = False
    rig.joy.buttons[0] = 1
    rig.wait(0.55)
    assert rig.values['/drive_mode/state'] == 'AUTONOMOUS:DISARMED'
    rig.expect('/current_gear', 1)
    rig.expect('/drive_mode/arm_ready', False)
    rig.joy.buttons[4] = 1
    rig.wait(0.2)
    assert rig.values['/motor_arbiter/state'] == 'DISARMED'
    rig.joy.buttons[0] = 0
    rig.release()
    rig.send_auto = True
    rig.decel = None
    rig.arm('AUTONOMOUS')
    rig.expect('/commands/motor/speed', 1444.5)
    rig.joy.axes[4] = 0.0
    rig.wait(0.2)
    assert rig.values['/commands/motor/speed'] == 1444.5
    rig.joy.axes[4] = 1.0
    rig.decel = 3.0
    rig.expect('/brake/selected_requested_deceleration', 3.0)
    rig.expect('/motor_arbiter/state', 'BRAKE')
    speed_history = rig.history['/commands/motor/speed']
    start = len(speed_history)
    rig.decel = None
    rig.expect('/motor_arbiter/state', 'FAULT')
    assert all(speed == 0.0 for speed in speed_history[start:])
    rig.expect('/commands/motor/brake', 30.0)
    rig.release()
    rig.toggle()
    assert rig.values['/drive_mode/state'] == 'AUTONOMOUS:INHIBITED'
    rig.reset()
    rig.arm('AUTONOMOUS')
    rig.expect('/commands/motor/speed', 1444.5)


@pytest.mark.parametrize('failure', ['drive', 'brake', 'manager', 'ttc', 'legacy_stop'])
def test_fault_responses(make_rig, failure):
    rig = make_rig()
    rig.ready('MANUAL')
    rig.toggle()
    rig.arm('AUTONOMOUS')
    rig.expect('/commands/motor/speed', 1444.5)
    if failure == 'brake':
        rig.joy.axes[3] = -1.0
        rig.expect('/motor_arbiter/state', 'BRAKE')
    speed_history = rig.history['/commands/motor/speed']
    start = len(speed_history)
    if failure in ('drive', 'brake'):
        rig.other_speed = 0.8
        rig.send_auto = False
    elif failure == 'ttc':
        rig.send_scan = False
    elif failure == 'manager':
        rig.stop_node('drive_mode_manager/drive_mode_manager')
    else:
        nonzero = AckermannDriveStamped()
        nonzero.drive.speed = 8.0
        rig.publishers['/safety/drive'].publish(nonzero)
        rig.wait(0.08)
        assert rig.values['/commands/motor/speed'] == 1444.5
        rig.publishers['/safety/drive'].publish(AckermannDriveStamped())
    rig.expect('/motor_arbiter/state', 'FAULT')
    rig.expect('/commands/motor/brake', 30.0)
    assert all(speed in (0.0, 1444.5) for speed in speed_history[start:])
    count = len(speed_history)
    rig.send_auto = rig.send_scan = True
    rig.joy.axes[3] = 1.0
    rig.wait(0.35)
    assert rig.values['/motor_arbiter/state'] == 'FAULT'
    assert len(rig.history['/commands/motor/speed']) == count
    if failure != 'manager':
        rig.reset()
        rig.wait(0.15)
        assert len(rig.history['/commands/motor/speed']) == count


@pytest.mark.parametrize('braking', [False, True])
def test_manual_source_loss_does_not_fall_back(make_rig, braking):
    rig = make_rig()
    rig.arm('MANUAL')
    rig.joy.axes[4] = -1.0
    rig.until(lambda: rig.values.get('/commands/motor/speed', 0.0) > 0.0)
    if braking:
        rig.joy.axes[3] = -1.0
        rig.expect('/motor_arbiter/state', 'BRAKE')
    speed_history = rig.history['/commands/motor/speed']
    start = len(speed_history)
    rig.stop_node('f1tenth_stack/throttle_mix')
    rig.expect('/motor_arbiter/state', 'FAULT')
    assert 1444.5 not in speed_history[start:]
    rig.expect('/commands/motor/brake', 30.0)
    rig.expect('/drive_mode/state', 'MANUAL:INHIBITED')
    count = len(rig.history['/commands/motor/speed'])
    rig.wait(0.25)
    assert len(rig.history['/commands/motor/speed']) == count


def test_follow_the_gap_arms_without_algorithm_restart(make_rig):
    rig = make_rig()
    rig.send_auto = False
    rig.send_telemetry = True
    rig.start('follow_the_gap', [
        'ros2', 'launch', 'follow_the_gap', 'follow_the_gap.launch.py'
    ])
    rig.ready('MANUAL')
    rig.toggle()
    rig.arm('AUTONOMOUS')
    rig.until(lambda: rig.values.get('/commands/motor/speed', 0.0) > 0.0)
    rig.release()
    rig.toggle()
    rig.ready('MANUAL')
    assert 'follow_the_gap' in rig.node.get_node_names()


@pytest.mark.parametrize('mode', ['manual', 'autonomous', 'switchable'])
def test_graph_ownership(make_rig, mode):
    rig = make_rig(mode)
    rig.until(lambda: 'ttc_safety' in rig.node.get_node_names(), 15.0)
    converter_input = 'drive_mode_manager' if mode == 'switchable' else 'ackermann_mux'
    for topic, owner in (
        ('/commands/motor/speed', 'motor_arbiter'),
        ('/commands/motor/brake', 'motor_arbiter'),
        ('/ackermann_cmd', converter_input),
    ):
        rig.until(lambda: [
            endpoint.node_name for endpoint in rig.node.get_publishers_info_by_topic(topic)
        ] == [owner])
    assert not {'vesc_driver_node', 'hokuyo', 'joy'} & set(rig.node.get_node_names())
    rig.expect('/motor_arbiter/state', 'DISARMED')
    rig.expect('/safety/brake_arbiter_healthy', True, 15.0)



def test_ttc_loss_in_manual(make_rig):
    rig = make_rig()
    rig.arm('MANUAL')
    rig.send_scan = False
    rig.expect('/safety/brake_arbiter_healthy', False)
    rig.expect('/motor_arbiter/state', 'FAULT')
    rig.expect('/commands/motor/brake', 30.0)
    assert rig.values['/drive_mode/state'].startswith('MANUAL:')


def test_negative_autonomous_and_legacy_speed_cannot_reverse(make_rig):
    rig = make_rig()
    rig.ready('MANUAL')
    rig.toggle()
    rig.arm('AUTONOMOUS')
    rig.expect('/commands/motor/speed', 1444.5)
    speeds = rig.history['/commands/motor/speed']
    count = len(speeds)
    legacy = AckermannDriveStamped()
    legacy.drive.speed = -2.0
    rig.publishers['/safety/drive'].publish(legacy)
    rig.wait(0.1)
    assert speeds[count:] and all(speed == 1444.5 for speed in speeds[count:])
    count = len(speeds)
    rig.auto_speed = -0.7
    rig.expect('/commands/motor/speed', 0.0)
    rig.wait(0.2)
    assert all(speed >= 0.0 for speed in speeds[count:])
    assert rig.values['/motor_arbiter/state'] == 'DRIVE'


def test_detected_joystick_loss_requires_release_after_reconnect(make_rig):
    rig = make_rig()
    rig.arm('MANUAL')
    rig.send_joy = False
    rig.expect('/brake/deadman/current', 30.0)
    rig.until(lambda: rig.values['/motor_arbiter/state'] in ('DISARMED', 'FAULT'))
    speeds = rig.history['/commands/motor/speed']
    count = len(speeds)
    rig.joy.buttons[0] = 1
    rig.send_joy = True
    rig.wait(0.40)
    assert len(speeds) == count
    assert rig.values['/drive_mode/state'].startswith('MANUAL:')
    assert rig.values['/motor_arbiter/state'] in ('DISARMED', 'FAULT')
    rig.joy.buttons[0] = 0
    if rig.values['/motor_arbiter/state'] == 'FAULT':
        rig.reset()
    else:
        rig.release()
    rig.arm('MANUAL')


def test_manager_process_restart_while_driving_does_not_rearm(make_rig):
    rig = make_rig()
    rig.arm('MANUAL')
    rig.stop_node('drive_mode_manager/drive_mode_manager')
    rig.start('restarted_manager', ['ros2', 'run', 'drive_mode_manager', 'drive_mode_manager'])
    rig.expect('/motor_arbiter/state', 'FAULT')
    rig.expect('/commands/motor/brake', 30.0)
    speeds = rig.history['/commands/motor/speed']
    count = len(speeds)
    rig.expect('/drive_mode/state', 'MANUAL:INHIBITED')
    rig.wait(0.3)
    assert len(speeds) == count
    rig.reset()
    rig.wait(0.15)
    assert len(speeds) == count
    rig.arm('MANUAL')



def select_direction(rig, reverse):
    rig.joy.buttons[5] = 1
    rig.expect('/manual_drive/reverse_selected', reverse)
    rig.wait(0.10)
    rig.joy.buttons[5] = 0
    rig.wait(0.15)


def front_obstacle(rig, distance):
    rig.scan.ranges = [
        distance if abs(rig.scan.angle_min + index * rig.scan.angle_increment) < 0.22 else 8.0
        for index in range(len(rig.scan.ranges))
    ]


def start_reverse(rig):
    rig.arm('MANUAL')
    select_direction(rig, True)
    rig.expect('/ttc/state', 'MANUAL_REVERSE_NO_REAR_TTC')
    rig.joy.axes[4] = -1.0
    rig.until(lambda: rig.values.get('/commands/motor/speed', 0.0) < 0.0)


def test_manual_reverse_proportional_steering_and_standstill(make_rig):
    rig = make_rig()
    rig.arm('MANUAL')
    rig.joy.axes[4] = -1.0
    rig.until(lambda: rig.values.get('/commands/motor/speed', 0.0) > 0.0)
    rig.velocity = 0.3
    rig.joy.axes[4] = 1.0
    rig.wait(0.2)
    rig.joy.buttons[5] = 1
    rig.wait(0.2)
    assert not any(rig.history.get('/manual_drive/reverse_selected', []))
    assert not any(speed < 0.0 for speed in rig.history['/commands/motor/speed'])
    assert 'Direction change requires neutral throttle and fresh standstill' in (
        rig.directory / 'bringup.log'
    ).read_text()
    rig.joy.buttons[5] = 0
    rig.velocity = 0.0
    rig.wait(0.2)
    select_direction(rig, True)
    rig.expect('/ttc/state', 'MANUAL_REVERSE_NO_REAR_TTC')
    rig.auto_steering = -0.25
    rig.joy.axes[0] = 0.5
    rig.joy.axes[4] = 0.0
    rig.until(lambda: rig.values.get('/commands/motor/speed', 0.0) < -4000.0)
    rig.until(lambda: abs(rig.values['/commands/servo/position'] - 0.32511) < 0.0001)
    rig.wait(0.45)
    partial = rig.values['/commands/motor/speed']
    rig.joy.axes[4] = -1.0
    rig.until(lambda: rig.values['/commands/motor/speed'] < partial - 200.0)
    assert min(rig.history['/commands/motor/speed']) >= -5778.0
    rig.joy.axes[4] = 1.0
    rig.velocity = -0.25
    rig.wait(0.2)
    rig.joy.buttons[5] = 1
    rig.wait(0.2)
    assert rig.values['/manual_drive/reverse_selected'] is True
    rig.joy.buttons[5] = 0
    rig.release()
    rig.toggle()
    assert rig.values['/drive_mode/state'].startswith('MANUAL:')
    rig.velocity = 0.0
    rig.wait(0.4)
    rig.toggle()
    rig.arm('AUTONOMOUS')
    rig.expect('/commands/motor/speed', 1444.5)


def test_front_obstacle_recovery_and_forward_gate(make_rig):
    rig = make_rig()
    rig.ready('MANUAL')
    front_obstacle(rig, 0.12)
    rig.expect('/ttc/active', True)
    select_direction(rig, True)
    rig.expect('/ttc/state', 'MANUAL_REVERSE_NO_REAR_TTC')
    rig.arm('MANUAL')
    rig.joy.axes[4] = -1.0
    rig.until(lambda: rig.values.get('/commands/motor/speed', 0.0) < 0.0)
    rig.joy.axes[4] = 1.0
    rig.expect('/commands/motor/speed', 0.0)
    start = len(rig.history['/commands/motor/speed'])
    select_direction(rig, False)
    rig.expect('/ttc/active', True)
    rig.joy.axes[4] = -1.0
    rig.wait(0.3)
    assert all(speed <= 0.0 for speed in rig.history['/commands/motor/speed'][start:])
    rig.expect('/commands/motor/brake', 30.0)


@pytest.mark.parametrize('failure', ['deadman', 'L2', 'joy', 'manager', 'ttc'])
def test_reverse_retains_safety_interlocks(make_rig, failure):
    rig = make_rig()
    start_reverse(rig)
    speeds = rig.history['/commands/motor/speed']
    if failure == 'deadman':
        rig.release()
        rig.expect('/motor_arbiter/state', 'DISARMED')
        count = len(speeds)
        rig.joy.axes[4] = -1.0
        rig.joy.buttons[4] = 1
        rig.wait(0.35)
        assert len(speeds) == count
        assert rig.values['/motor_arbiter/state'] == 'DISARMED'
    elif failure == 'L2':
        rig.joy.axes[3] = -1.0
        rig.expect('/brake/manual/current', 30.0)
        rig.expect('/motor_arbiter/state', 'BRAKE')
        rig.expect('/commands/motor/brake', 30.0)
        count = len(speeds)
        rig.joy.axes[3] = 1.0
        rig.wait(0.25)
        assert all(speed == 0.0 for speed in speeds[count:])
    elif failure == 'joy':
        rig.send_joy = False
        rig.expect('/brake/deadman/current', 30.0)
        rig.until(lambda: rig.values['/motor_arbiter/state'] in ('DISARMED', 'FAULT'))
        count = len(speeds)
        rig.send_joy = True
        rig.wait(0.35)
        assert len(speeds) == count
    else:
        if failure == 'manager':
            rig.stop_node('drive_mode_manager/drive_mode_manager')
        else:
            rig.send_scan = False
            rig.expect('/safety/brake_arbiter_healthy', False)
        rig.expect('/motor_arbiter/state', 'FAULT')
        rig.expect('/commands/motor/brake', 30.0)
        count = len(speeds)
        rig.send_scan = True
        rig.wait(0.25)
        assert len(speeds) == count


def v3_status(rig):
    return json.loads(rig.values.get('/ttc/v3/diagnostics', '{}'))


def v3_wall(rig, bumper_clearance):
    # The fixture's centered scanner is 0.15 m behind the bumper.
    distance = bumper_clearance + .15
    rig.scan.ranges = [
        min(15., distance / math.cos(angle)) if abs(angle) < math.pi / 2 else 15.
        for angle in (rig.scan.angle_min + i * rig.scan.angle_increment
                      for i in range(len(rig.scan.ranges)))
    ]


@pytest.mark.parametrize('trigger', ['CONVENTIONAL_TTC', 'STOPPING_DISTANCE', 'MINIMUM_CLEARANCE'])
def test_v3_full_emergency_chain(make_rig, trigger):
    rig = make_rig(v3=True)
    rig.arm('MANUAL')
    if trigger == 'CONVENTIONAL_TTC':
        rig.velocity = 3.
        rig.until(lambda: v3_status(rig).get('measured_speed_mps') == 3.)
        for degrees in (13.75, 14, 14.25):
            index = round((math.radians(degrees) - rig.scan.angle_min)
                          / rig.scan.angle_increment)
            rig.scan.ranges[index] = 1.42
    elif trigger == 'STOPPING_DISTANCE':
        v3_wall(rig, 1.30)
        rig.joy.buttons[3] = 1
        rig.expect('/current_gear', 2)
        rig.joy.buttons[3] = 0
        # A standstill estimate with an unsafe high intent must not send that intent.
        count = len(rig.history.get('/commands/motor/speed', []))
        rig.joy.axes[4] = -1.
    else:
        v3_wall(rig, .10)
    rig.until(lambda: v3_status(rig).get('braking_reason') == trigger)
    assert v3_status(rig)['triggers'] == [trigger]
    rig.expect('/brake/ttc/current', 30.)
    rig.expect('/brake/active_source', 'ttc')
    rig.expect('/motor_arbiter/state', 'BRAKE')
    rig.expect('/commands/motor/brake', 30.)
    speeds = rig.history.get('/commands/motor/speed', [])
    if trigger == 'STOPPING_DISTANCE':
        assert all(speed == 0. for speed in speeds[count:])
        assert v3_status(rig)['measured_speed_mps'] == 0.
        assert v3_status(rig)['commanded_speed_mps'] > 0.
    count = len(speeds)
    rig.wait(.23)
    assert len(speeds) == count
    rig.send_scan = False
    rig.until(lambda: v3_status(rig).get('health_fault') == 'STALE_SCAN')
    rig.expect('/motor_arbiter/state', 'FAULT')
    rig.expect('/commands/motor/brake', 30.)


def test_v3_initial_arming_and_mode_change_blocked_by_minimum_clearance(make_rig):
    rig = make_rig(v3=True)
    v3_wall(rig, .10)
    rig.until(lambda: v3_status(rig).get('braking_reason') == 'MINIMUM_CLEARANCE', 15.)
    rig.expect('/brake/ttc/current', 30.)
    rig.joy.buttons[4] = 1
    rig.wait(.35)
    rig.expect('/motor_arbiter/state', 'DISARMED')
    rig.release()
    rig.wait(.35)
    rig.toggle()
    rig.until(lambda: rig.values.get('/drive_mode/state', '').startswith('AUTONOMOUS:'))
    rig.joy.buttons[4] = 1
    rig.wait(.35)
    assert rig.values['/motor_arbiter/state'] == 'DISARMED'
    assert not rig.history.get('/commands/motor/speed')


def test_v3_supervised_reverse_and_forward_rearm(make_rig):
    rig = make_rig(v3=True)
    rig.ready('MANUAL')
    v3_wall(rig, .10)
    rig.until(lambda: v3_status(rig).get('braking_reason') == 'MINIMUM_CLEARANCE')
    select_direction(rig, True)
    rig.expect('/ttc/state', 'MANUAL_REVERSE_NO_REAR_TTC')
    assert v3_status(rig)['manual_reverse_exemption']
    rig.arm('MANUAL')
    rig.joy.axes[4] = -1.
    rig.until(lambda: rig.values.get('/commands/motor/speed', 0.) < 0.)
    rig.release()
    rig.expect('/motor_arbiter/state', 'DISARMED')
    select_direction(rig, False)
    rig.until(lambda: v3_status(rig).get('braking_reason') == 'MINIMUM_CLEARANCE')
    start = len(rig.history['/commands/motor/speed'])
    rig.joy.buttons[4] = 1
    rig.wait(.35)
    assert len(rig.history['/commands/motor/speed']) == start
    rig.release()
    v3_wall(rig, 4.)
    rig.arm('MANUAL')
    rig.joy.axes[4] = -.5
    rig.until(lambda: rig.values.get('/commands/motor/speed', 0.) > 0.)


@pytest.mark.parametrize('failure', ['INVALID_SCAN', 'STALE_ODOMETRY', 'INVALID_ODOMETRY',
                                     'INVALID_STEERING_INFORMATION', 'PERMISSION_FAULT',
                                     'INSUFFICIENT_FOOTPRINT_COVERAGE'])
def test_v3_reports_individual_input_failures(make_rig, failure):
    rig = make_rig(v3=True)
    rig.ready('MANUAL')
    if failure == 'INVALID_SCAN':
        rig.scan.ranges = [float('nan')] * len(rig.scan.ranges)
    elif failure == 'STALE_ODOMETRY':
        rig.send_odom = False
    elif failure == 'INVALID_ODOMETRY':
        rig.velocity = math.nan
    elif failure == 'INVALID_STEERING_INFORMATION':
        rig.echo_servo = False
    elif failure == 'PERMISSION_FAULT':
        rig.stop_node('joy_safety/joy_safety_node')
    else:
        rig.scan.ranges[len(rig.scan.ranges)//2] = float('inf')
    rig.until(lambda: v3_status(rig).get('health_fault') == failure)
    rig.expect('/safety/brake_arbiter_healthy', False)
    assert rig.values['/motor_arbiter/state'] == 'DISARMED'


@pytest.mark.parametrize('driver', ['enable_hardware', 'enable_lidar', 'enable_joystick'])
def test_v3_rejects_physical_driver_launch(driver):
    from launch import LaunchContext

    path = Path(get_package_share_directory('f1tenth_stack')) / 'launch' / 'bringup_launch.py'
    spec = importlib.util.spec_from_file_location('bringup_configuration', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    context.launch_configurations.update({
        'driving_mode': 'switchable', 'manual_without_ttc': 'false',
        'ttc_v3_simulation': 'true', 'enable_hardware': 'false',
        'enable_lidar': 'false', 'enable_joystick': 'false', driver: 'true',
    })
    # Exercise launch configuration only; no process actions are executed.
    with pytest.raises(RuntimeError, match='all physical drivers disabled'):
        module.launch_setup(context)
