"""Conservative rectangular sweep for the explicitly synthetic V3 profile."""

from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class GuardResult:
    required: float
    clearance: float | None
    coverage: bool
    trigger: str | None
    speed_bound: float
    horizon: float


@dataclass(frozen=True)
class SweepConfig:
    reaction_latency_s: float
    conservative_deceleration_mps2: float
    reaction_acceleration_mps2: float
    stopping_margin_m: float
    minimum_forward_clearance_m: float
    vehicle_width_m: float
    lidar_to_front_bumper_m: float
    rear_overhang_m: float
    lidar_x_m: float
    lidar_y_m: float
    lidar_yaw_rad: float
    wheelbase_m: float
    steering_uncertainty_rad: float
    footprint_padding_m: float
    sweep_step_m: float
    maximum_simulated_speed_mps: float
    maximum_steering_rad: float
    maximum_beam_step_rad: float
    servo_center: float
    servo_per_steering_rad: float

    def __post_init__(self):
        if not all(math.isfinite(value) for value in vars(self).values()):
            raise ValueError('V3 requires finite, explicitly supplied fixture parameters')
        nonnegative = (
            self.reaction_acceleration_mps2, self.stopping_margin_m,
            self.steering_uncertainty_rad, self.footprint_padding_m,
        )
        positive = (
            self.reaction_latency_s, self.conservative_deceleration_mps2,
            self.minimum_forward_clearance_m, self.vehicle_width_m,
            self.lidar_to_front_bumper_m, self.rear_overhang_m, self.wheelbase_m,
            self.sweep_step_m, self.maximum_simulated_speed_mps,
            self.maximum_steering_rad, self.maximum_beam_step_rad,
        )
        if (
            min(nonnegative) < 0 or min(positive) <= 0
            or self.servo_per_steering_rad == 0
            or not 0.0 <= self.servo_center <= 1.0
            or self.maximum_steering_rad + self.steering_uncertainty_rad >= math.pi / 2
            or not -self.rear_overhang_m < self.lidar_x_m
            or abs(self.lidar_y_m) >= self.vehicle_width_m / 2
            or self.maximum_beam_step_rad > math.radians(2)
            or self.sweep_step_m > 0.25
            or self.horizon(self.maximum_simulated_speed_mps) / self.sweep_step_m > 512
        ):
            raise ValueError('Invalid V3 simulation geometry or evaluation bounds')

    @property
    def front_x(self):
        return self.lidar_x_m + self.lidar_to_front_bumper_m

    def stopping_distance(self, speed):
        tau = self.reaction_latency_s
        acceleration = self.reaction_acceleration_mps2
        brake_entry_speed = speed + acceleration * tau
        return (
            speed * tau + 0.5 * acceleration * tau**2
            + brake_entry_speed**2 / (2 * self.conservative_deceleration_mps2)
            + self.stopping_margin_m
        )

    def horizon(self, speed):
        return max(self.minimum_forward_clearance_m, self.stopping_distance(speed))


def ray_box(ox, oy, dx, dy, xmin, xmax, half_width):
    """Vectorized ray intersection with one rectangle in its local frame."""
    def slab(origin, direction, lower, upper):
        parallel = np.abs(direction) < 1e-12
        divisor = np.where(parallel, 1., direction)
        first = (lower - origin) / divisor
        second = (upper - origin) / divisor
        near, far = np.minimum(first, second), np.maximum(first, second)
        inside = lower <= origin <= upper
        return (
            np.where(parallel, -np.inf if inside else np.inf, near),
            np.where(parallel, np.inf if inside else -np.inf, far),
        )

    x0, x1 = slab(ox, dx, xmin, xmax)
    y0, y1 = slab(oy, dy, -half_width, half_width)
    return np.maximum(0., np.maximum(x0, y0)), np.minimum(x1, y1)


def evaluate(config, scan, measured_speed, requested_speed, steering, requested_steering):
    """A conservative first-hit arclength and per-ray swept-region observability."""
    speed = max(0., measured_speed, requested_speed)
    required = config.stopping_distance(speed)
    horizon = config.horizon(speed)
    step = abs(scan.angle_increment)
    if (
        speed > config.maximum_simulated_speed_mps
        or not 2 * math.pi / 4096 <= step <= config.maximum_beam_step_rad
        or len(scan.ranges) * step > 2 * math.pi + step / 2
        or not math.isclose(
            scan.angle_min + (len(scan.ranges) - 1) * scan.angle_increment,
            scan.angle_max, abs_tol=step / 2,
        )
    ):
        return GuardResult(required, None, False, None, speed, horizon)

    # Fill unobserved angles with unknown beams, so a turn into the blind
    # sector cannot silently pass the coverage check.
    ranges = np.asarray(scan.ranges, dtype=float)
    start = min(scan.angle_min, scan.angle_min + (len(ranges) - 1) * scan.angle_increment)
    if scan.angle_increment < 0:
        ranges = ranges[::-1]
    extra = max(0, math.floor(2 * math.pi / step + 1e-4) - len(ranges))
    ranges = np.concatenate((ranges, np.full(extra, np.nan)))
    angle = start + step * np.arange(len(ranges)) + config.lidar_yaw_rad
    dx, dy = np.cos(angle), np.sin(angle)
    valid = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max)
    ox, oy = config.lidar_x_m, config.lidar_y_m
    xmin, xmax, width = -config.rear_overhang_m, config.front_x, config.vehicle_width_m / 2
    _, self_exit = ray_box(ox, oy, dx, dy, xmin, xmax, width)

    curvature = math.tan(steering) / config.wheelbase_m
    lower = math.tan(min(steering, requested_steering) - config.steering_uncertainty_rad)
    upper = math.tan(max(steering, requested_steering) + config.steering_uncertainty_rad)
    max_change = max(abs(lower / config.wheelbase_m - curvature),
                     abs(upper / config.wheelbase_m - curvature))
    max_curvature = max(abs(lower), abs(upper)) / config.wheelbase_m
    radius = math.hypot(max(-xmin, xmax), width)
    count = max(1, math.ceil(horizon / config.sweep_step_m))
    spacing = horizon / count
    # Account for pose sampling and for points between adjacent beam centers.
    pose_padding = spacing / 2 * (1 + radius * max_curvature)
    ray_padding = (horizon + radius + math.hypot(ox, oy)) * math.sin(step / 2)
    base_pad = config.footprint_padding_m + pose_padding + ray_padding
    _, initial_padded_exit = ray_box(
        ox, oy, dx, dy, xmin - base_pad, xmax + base_pad, width + base_pad
    )
    required_range = np.zeros_like(ranges)
    observed_obstacle = np.zeros_like(valid)
    clearance = None
    for index in range(count + 1):
        s = index * spacing
        yaw = s * curvature
        if abs(curvature) < 1e-9:
            x, y = s, 0.
        else:
            x = math.sin(yaw) / curvature
            y = (1 - math.cos(yaw)) / curvature
        c, d = math.cos(yaw), math.sin(yaw)
        # For bounded curvature error, heading error <= delta_k*s and
        # translation error <= delta_k*s²/2, including changing steering.
        uncertainty = max_change * (s * s / 2 + radius * s)
        pad = base_pad + uncertainty
        near, far = ray_box(
            c * (ox - x) + d * (oy - y), -d * (ox - x) + c * (oy - y),
            c * dx + d * dy, -d * dx + c * dy, xmin - pad, xmax + pad, width + pad,
        )
        # Include any turn-induced rear/side swing outside the original padded
        # footprint. The stationary rear padding itself needs no forward scan.
        forward_region = (dx >= 0.) | (far > initial_padded_exit + 1e-8)
        intersects = (far >= near) & (far > self_exit + 1e-8) & forward_region
        required_range = np.maximum(required_range, np.where(intersects, far, 0.))
        # Positive returns in the forward body region are also hazards, even
        # if an object is already closer than the nominal front bumper.
        hits = valid & forward_region & (far >= near) & (ranges >= near) & (ranges <= far)
        observed_obstacle |= hits
        if clearance is None and np.any(hits):
            clearance = max(0., s - spacing / 2)

    covered = bool(np.all(
        (required_range == 0) | observed_obstacle | (valid & (ranges >= required_range))
    ))
    trigger = None
    if clearance is not None:
        if clearance <= config.minimum_forward_clearance_m:
            trigger = 'MINIMUM_CLEARANCE'
        elif clearance <= required:
            trigger = 'STOPPING_DISTANCE'
    return GuardResult(required, clearance, covered, trigger, speed, horizon)
