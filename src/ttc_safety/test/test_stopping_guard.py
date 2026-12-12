"""Synthetic geometry tests. These fixtures are not physical calibration."""

import math

import numpy as np
import pytest
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Header
import yaml

from ttc_safety.stopping_guard import SweepConfig, evaluate


@pytest.fixture
def config():
    from pathlib import Path
    fixture = Path(__file__).resolve().parents[1] / 'config' / 'ttc_v3_simulation.yaml'
    values = yaml.safe_load(fixture.read_text())['ttc_safety']['ros__parameters']
    values.pop('stopping_guard_profile')
    return SweepConfig(**values)


def scan(coverage=180, distance=15.):
    step = math.radians(.25)
    count = 1 + round(coverage * 8) - int(coverage == 180)
    start = math.radians(-coverage)
    return LaserScan(
        header=Header(frame_id='laser'),
        angle_min=start, angle_max=start + (count - 1) * step, angle_increment=step,
        range_min=.05, range_max=20., ranges=[distance] * count,
    )


def wall(config, clearance):
    message = scan()
    dx = config.lidar_to_front_bumper_m + clearance
    angles = message.angle_min + np.arange(len(message.ranges)) * message.angle_increment
    message.ranges = [
        min(15., dx / math.cos(angle)) if abs(angle) < math.pi / 2 else 15.
        for angle in angles
    ]
    return message


def points(config, *positions):
    message = scan()
    for x, y in positions:
        dx, dy = x - config.lidar_x_m, y - config.lidar_y_m
        angle = math.atan2(dy, dx)
        index = round((angle - message.angle_min) / message.angle_increment)
        message.ranges[index] = math.hypot(dx, dy)
    return message


@pytest.mark.parametrize('speed', [1.5, 3.0, 4.7])
def test_straight_wall_at_multiple_speeds(config, speed):
    distance = config.stopping_distance(speed)
    close = evaluate(config, wall(config, distance - .15), speed, 0., 0., 0.)
    assert close.trigger == 'STOPPING_DISTANCE'
    assert close.clearance < distance
    clear = evaluate(config, wall(config, distance + (.55 if speed == 4.7 else .20)), speed, 0., 0., 0.)
    assert clear.trigger is None and clear.coverage


def test_reaction_acceleration_and_high_request_at_rest(config):
    speed = 3.
    naive = speed * .15 + speed**2 / (2 * 2.5) + .10
    conservative = speed * .15 + .5 * .15**2 + (speed + .15)**2 / (2 * 2.5) + .10
    assert config.stopping_distance(speed) == pytest.approx(conservative)
    assert conservative > naive
    # Compare the same scan at the same measured velocity with different intents.
    message = wall(config, 1.30)
    assert evaluate(config, message, 0., 0., 0., 0.).trigger is None
    result = evaluate(config, message, 0., speed, 0., 0.)
    assert result.trigger == 'STOPPING_DISTANCE' and result.speed_bound == speed


@pytest.mark.parametrize('speed', [0.0, .05])
def test_minimum_clearance_at_rest_and_creep(config, speed):
    assert evaluate(config, wall(config, .12), speed, 0., 0., 0.).trigger == 'MINIMUM_CLEARANCE'
    clear = evaluate(config, wall(config, .34), speed, 0., 0., 0.)
    assert clear.trigger is None and clear.coverage


@pytest.mark.parametrize('count', [1, 2])
def test_narrow_off_center_return(config, count):
    obstacle = [(0.58, .125)]
    if count == 2:
        obstacle.append((.59, .130))
    assert evaluate(config, points(config, *obstacle), 1.5, 0., 0., 0.).trigger
    outside = evaluate(config, points(config, (.58, .43)), 1.5, 0., 0., 0.)
    assert outside.trigger is None


def test_steering_change_includes_actuator_uncertainty(config):
    obstacle = points(config, (.90, .39))
    assert evaluate(config, obstacle, 1.5, 0., 0., 0.).trigger is None
    assert evaluate(config, obstacle, 1.5, 0., .17, .17).trigger
    # The old servo echo is straight while the future steering is turning.
    assert evaluate(config, obstacle, 1.5, 0., 0., .17).trigger


def test_parallel_corridor(config):
    message = scan()
    angles = message.angle_min + np.arange(len(message.ranges)) * message.angle_increment
    message.ranges = [
        min(15., .30 / abs(math.sin(angle))) if abs(math.sin(angle)) > 1e-5 else 15.
        for angle in angles
    ]
    result = evaluate(config, message, 1.5, 0., 0., 0.)
    assert result.trigger is None and result.coverage


@pytest.mark.parametrize('value', [float('nan'), float('inf'), 0.02])
def test_unknown_forward_ray_is_not_clear(config, value):
    message = scan()
    message.ranges[len(message.ranges)//2] = value
    result = evaluate(config, message, 1.5, 0., 0., 0.)
    assert not result.coverage and result.trigger is None


def test_scan_sector_and_maximum_simulated_speed(config):
    assert not evaluate(config, scan(coverage=5), 1.5, 0., 0., 0.).coverage
    assert not evaluate(config, scan(coverage=135), 4.7, 0., 0., 0.).coverage
    assert evaluate(config, scan(), 4.7, 0., 0., 0.).coverage
    assert not evaluate(config, scan(), 4.71, 0., 0., 0.).coverage


def test_tiny_beam_increment_does_not_allocate_unbounded_coverage(config):
    message = scan()
    message.angle_increment = 1e-9
    assert not evaluate(config, message, 1., 0., 0., 0.).coverage
