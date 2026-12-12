#!/usr/bin/env python3

import math
import time

import rclpy

from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import QoSProfile

from std_msgs.msg import Float64, Bool, String


class BrakeRequestArbiter(Node):
    """
    F1TENTH brake-current request arbiter.

    All inputs and outputs represent positive motor braking
    current in amperes.

    Responsibilities:
        - Validate incoming braking requests.
        - Monitor request freshness.
        - Select the largest valid current request.
        - Enforce the global braking current ceiling.
        - Report missing or invalid required inputs.

    This node does NOT:
        - Calculate vehicle deceleration.
        - Control motor speed.
        - Communicate directly with the VESC.
        - Grant permission to drive.
        - Clear latched motor faults.
    """

    def __init__(self):
        super().__init__('brake_request_arbiter')

        # ============================================================
        # PARAMETERS - INPUT TOPICS
        # ============================================================

        self.declare_parameter(
            'controller_current_topic',
            '/brake/controller/current'
        )

        self.declare_parameter(
            'manual_current_topic',
            '/brake/manual/current'
        )

        self.declare_parameter(
            'deadman_current_topic',
            '/brake/deadman/current'
        )

        self.declare_parameter(
            'ttc_current_topic',
            '/brake/ttc/current'
        )

        # ============================================================
        # PARAMETERS - OUTPUT TOPICS
        # ============================================================

        self.declare_parameter(
            'output_topic',
            '/brake/selected_current'
        )

        self.declare_parameter(
            'health_topic',
            '/safety/brake_arbiter_healthy'
        )

        self.declare_parameter(
            'active_source_topic',
            '/brake/active_source'
        )

        # ============================================================
        # PARAMETERS - CONTROL
        # ============================================================

        self.declare_parameter('control_rate', 100.0)

        self.declare_parameter(
            'maximum_brake_current', 60.0
        )

        self.declare_parameter('zero_threshold', 0.01)

        # ============================================================
        # PARAMETERS - REQUEST WATCHDOGS
        # ============================================================

        self.declare_parameter('controller_timeout', 0.10)
        self.declare_parameter('manual_timeout', 0.15)
        self.declare_parameter('deadman_timeout', 0.15)
        self.declare_parameter('ttc_timeout', 0.15)

        # ============================================================
        # PARAMETERS - REQUIRED SOURCES
        # ============================================================

        self.declare_parameter('require_controller', True)
        self.declare_parameter('require_manual', True)
        self.declare_parameter('require_deadman', True)
        self.declare_parameter('require_ttc', True)

        # ============================================================
        # LOAD PARAMETERS
        # ============================================================

        self.control_rate = float(
            self.get_parameter('control_rate').value
        )

        self.maximum_brake_current = float(
            self.get_parameter('maximum_brake_current').value
        )

        self.zero_threshold = float(
            self.get_parameter('zero_threshold').value
        )

        self.output_topic = self.get_parameter(
            'output_topic'
        ).value

        self.health_topic = self.get_parameter(
            'health_topic'
        ).value

        self.active_source_topic = self.get_parameter(
            'active_source_topic'
        ).value

        # ============================================================
        # VALIDATE CONFIGURATION
        # ============================================================

        if (
            not math.isfinite(self.control_rate)
            or self.control_rate <= 0.0
        ):
            raise ValueError('Invalid control_rate')

        if (
            not math.isfinite(self.maximum_brake_current)
            or self.maximum_brake_current <= 0.0
            or self.maximum_brake_current > 60.0
        ):
            raise ValueError('Invalid maximum_brake_current')

        if (
            not math.isfinite(self.zero_threshold)
            or self.zero_threshold < 0.0
            or self.zero_threshold >= self.maximum_brake_current
        ):
            raise ValueError('Invalid zero_threshold')

        # ============================================================
        # SOURCE CONFIGURATION
        # ============================================================

        self.sources = {}

        for name in (
            'controller',
            'manual',
            'deadman',
            'ttc'
        ):

            topic = self.get_parameter(
                f'{name}_current_topic'
            ).value

            timeout = float(
                self.get_parameter(
                    f'{name}_timeout'
                ).value
            )

            required = bool(
                self.get_parameter(
                    f'require_{name}'
                ).value
            )

            if (
                not math.isfinite(timeout)
                or timeout <= 0.0
            ):
                raise ValueError(
                    f'Invalid timeout for {name}'
                )

            self.sources[name] = {
                'topic': topic,
                'timeout': timeout,
                'required': required,
                'current': 0.0,
                'last_received': None,
                'valid': False,
                'last_callback': None,
                'max_callback_interval': 0.0,
                'last_raw_current': None,
                'last_invalid_current': None,
                'invalid_count': 0,
                'next_fault_log': 0.0,
                'seen': False,
                'was_braking': False,
            }

        self.last_timer = None
        self.max_timer_interval = 0.0

        # ============================================================
        # QOS
        # ============================================================

        # Keep only the latest command instead of allowing a large
        # backlog of old braking requests to accumulate.

        qos = QoSProfile(depth=1)

        # ============================================================
        # SUBSCRIBERS
        # ============================================================

        self.input_subscriptions = []

        for name, source in self.sources.items():

            subscription = self.create_subscription(
                Float64,
                source['topic'],
                lambda msg, source_name=name:
                    self.request_callback(msg, source_name),
                qos
            )

            self.input_subscriptions.append(subscription)

        # ============================================================
        # PUBLISHERS
        # ============================================================

        self.output_pub = self.create_publisher(
            Float64,
            self.output_topic,
            qos
        )

        self.health_pub = self.create_publisher(
            Bool,
            self.health_topic,
            qos
        )

        self.active_source_pub = self.create_publisher(
            String,
            self.active_source_topic,
            qos
        )

        # ============================================================
        # CONTROL LOOP
        # ============================================================

        # Use steady time for safety supervision so changes to
        # ROS time do not suspend the watchdog timer.

        self.steady_clock = Clock(
            clock_type=ClockType.STEADY_TIME
        )

        self.timer = self.create_timer(
            1.0 / self.control_rate,
            self.control_loop,
            clock=self.steady_clock
        )

        # ============================================================
        # STARTUP LOGGING
        # ============================================================

        self.get_logger().info(
            'Brake Request Arbiter started'
        )

        for name, source in self.sources.items():

            self.get_logger().info(
                f'{name}: {source["topic"]}, '
                f'required={source["required"]}, '
                f'timeout={source["timeout"]:.3f}s'
            )

        self.get_logger().info(
            f'Maximum brake current: '
            f'{self.maximum_brake_current:.1f} A'
        )

        self.get_logger().info(
            f'Output: {self.output_topic}'
        )

    # ================================================================
    # INPUT CALLBACK
    # ================================================================

    def request_callback(self, msg, source_name):

        source = self.sources[source_name]

        requested = float(msg.data)

        now = time.monotonic()
        previous_callback = source['last_callback']
        if previous_callback is None:
            # The startup missing-source report must not suppress the first runtime fault.
            source['next_fault_log'] = now
        else:
            source['max_callback_interval'] = max(
                source['max_callback_interval'], now - previous_callback
            )
        source['last_callback'] = now
        source['last_raw_current'] = requested
        source['seen'] = True

        # Reject NaN, infinity and negative current.
        # Invalid messages are not valid zero-current requests.

        if (
            not math.isfinite(requested)
            or requested < 0.0
        ):

            source['valid'] = False
            source['last_invalid_current'] = requested
            source['invalid_count'] += 1
            return

        requested = min(
            requested,
            self.maximum_brake_current
        )

        if requested < self.zero_threshold:
            requested = 0.0

        source['current'] = requested

        # Monotonic time is independent of wall-clock adjustments.

        source['last_received'] = now

        source['valid'] = True

        source['was_braking'] = requested > 0.0

    # ================================================================
    # REQUEST WATCHDOG
    # ================================================================

    def request_is_fresh(self, source, now):

        if not source['valid']:
            return False

        if source['last_received'] is None:
            return False

        age = now - source['last_received']

        return (
            0.0 <= age <= source['timeout']
        )

    # ================================================================
    # MAIN CONTROL LOOP
    # ================================================================

    def control_loop(self):

        now = time.monotonic()

        if self.last_timer is not None:
            self.max_timer_interval = max(
                self.max_timer_interval, now - self.last_timer
            )
        self.last_timer = now

        active_requests = {}

        faults = []

        # ============================================================
        # CHECK SOURCE VALIDITY
        # ============================================================

        for name, source in self.sources.items():

            fresh = self.request_is_fresh(
                source,
                now
            )

            if fresh:

                active_requests[name] = source['current']

                continue

            # A required source must always provide fresh messages.
            #
            # An optional source that disappears during active
            # braking must also be reported as unhealthy.
            #
            # Invalid received messages are always reported.

            if (
                source['required']
                or source['was_braking']
                or (
                    source['seen']
                    and not source['valid']
                )
            ):

                faults.append(name)

        healthy = len(faults) == 0

        # ============================================================
        # CURRENT ARBITRATION
        # ============================================================

        selected_current = 0.0

        winner = 'none'

        # Safety sources win equal-current ties for diagnostics.
        # Requests are never added together.

        for name in (
            'deadman',
            'ttc',
            'manual',
            'controller'
        ):

            current = active_requests.get(name, 0.0)

            if current > selected_current:

                selected_current = current

                winner = name

        selected_current = min(
            selected_current,
            self.maximum_brake_current
        )

        # ============================================================
        # PUBLISH HEALTH STATUS
        # ============================================================

        health_msg = Bool()

        health_msg.data = healthy

        self.health_pub.publish(health_msg)

        # ============================================================
        # PUBLISH SELECTED CURRENT
        # ============================================================

        output = Float64()

        output.data = selected_current

        self.output_pub.publish(output)

        # ============================================================
        # PUBLISH ACTIVE SOURCE
        # ============================================================

        source_msg = String()

        if healthy:

            source_msg.data = winner

        else:

            source_msg.data = (
                'FAULT: ' + ', '.join(faults)
            )

        self.active_source_pub.publish(source_msg)

        # Publish safety outputs before logging. Limit repeated faults per source.
        for name, source in self.sources.items():
            invalid_count = source['invalid_count']
            if (name not in faults and not invalid_count) or now < source['next_fault_log']:
                continue

            last_valid = source['last_received']
            last_callback = source['last_callback']
            age = f'{now - last_valid:.6f}s' if last_valid is not None else 'never'
            callback_age = (
                f'{now - last_callback:.6f}s' if last_callback is not None else 'never'
            )
            self.get_logger().error(
                f'Brake input source={name} fault={name in faults} '
                f'valid={source["valid"]} valid_age={age} callback_age={callback_age} '
                f'timeout={source["timeout"]:.3f}s current={source["current"]:.3f}A '
                f'last_raw_current={source["last_raw_current"]!r} '
                f'invalid_count={invalid_count} '
                f'last_invalid_current={source["last_invalid_current"]!r} '
                f'max_callback_interval={source["max_callback_interval"]:.6f}s '
                f'max_timer_interval={self.max_timer_interval:.6f}s'
            )
            source['next_fault_log'] = now + 2.0
            source['invalid_count'] = 0
            source['last_invalid_current'] = None


def main(args=None):

    rclpy.init(args=args)

    node = BrakeRequestArbiter()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        node.destroy_node()

        rclpy.shutdown()


if __name__ == '__main__':

    main()