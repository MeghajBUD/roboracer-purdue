# Switchable drive safety protocol

## Manager session and arming

Each manager process creates a random, nonzero 64-bit session ID. The reliable,
volatile depth-one /drive_mode/heartbeat message is a UInt64MultiArray with
fields [session, sequence, ready, stop, confirmation]. Ready and stop are
binary flags. Confirmation is zero outside a qualifying arm attempt. The
motor arbiter accepts increasing sequence numbers within the current session.
Delayed messages from retired sessions cannot refresh its watchdog or confirm
an attempt. /drive_mode/arm_ready remains a diagnostic Bool.

The motor retires its current session on receipt of a different valid session.
A change during motor ARMING, DRIVE, or BRAKE latches the existing motor fault.
Disarmed adoption requires fresh false drive permission, a release
qualification, no latched fault, a ready heartbeat without stop, and no
confirmation. An active fault needs the existing deliberate reset before the
new session can qualify. A gap longer than the existing manager timeout is
checked before a same-session callback can refresh the receipt time.

At an eligible L1 permission edge, the motor creates a new monotonic
challenge and clears previous confirmation. It publishes [session, challenge]
as a UInt64MultiArray on /drive_mode/arm_challenge. The manager echoes the
challenge in its heartbeat only after accepting L1 and observing motor
ARMING. The motor requires the challenge from its current session and fresh
readiness throughout neutral settling. Non-matching confirmations cannot
advance it. A rejected attempt requires another release and press.

The session ID is a process identifier. It does not authenticate publishers.
Run one manager and keep the supported publisher topology. Deploy both ends of
the protocol together.

## Receipt time and input interruption

The elapsed monotonic time is checked before valid Joy receipt timestamps
are replaced. A detected interruption clears edge qualification. Joy safety
publishes braking and false permission on detecting a gap. The manager
inhibits the current attempt or drive cycle, and throttle mix clears its
previous speed and requires a new released-L1 observation. A held Square
after a detected gap cannot supply a rising edge until it is released.

The SDL joy driver tracks the device instance and removal internally. The
published Joy message contains a header, axes and buttons. It does not carry
the driver device instance, a reconnect generation, or a reliable disconnect
event. A quick disconnect/reconnect with no observable frame gap or invalid
frame, a driver-generated initial released frame, and a publisher repeating
cached joystick state cannot reliably be distinguished from valid input using
this interface. Bench-check the physical driver's behavior with held buttons.

For legacy /drive, a new sample means the active subscriber received a
sample after its current admission boundary. Retired callbacks are ignored
and cached samples are discarded. Receipt freshness cannot establish the age
of an upstream control decision when a controller republishes an old
setpoint or does not provide a reliable timestamp.

## Operator-supervised manual reverse

In switchable mode, R1 changes manual direction only at fresh measured planar
standstill (at most 0.05 m/s) with neutral R2. A direction change also requires
the preceding commanded speed to be neutral. R1 works with L1 released, so an
operator can deliberately select reverse while recovering from a front TTC stop.
The manual direction heartbeat carries the current manual generation. The
manager rejects stale directions and directions from an older mode generation.
Autonomous negative speed is always reduced to zero.

The switchable reverse command maps the usable R2 range from the existing
0.60 m/s moving floor to the configured 1.0 m/s ceiling, with the existing gear
smoothing and zero command at neutral. A reverse ceiling below the configured
moving floor inhibits reverse selection. These are command values. The minimum
reliable physical reverse speed has not been verified.

The manager publishes /drive_mode/reverse_context as [session, revision,
reverse]. A new revision invalidates the old acknowledgement. TTC acknowledges
on /ttc/reverse_context_ack after a fresh, valid scan under that context, when
scan, signed odometry and permission inputs are healthy and TTC is clear.
Nonzero speed requires a fresh matching acknowledgement. A fresh manual
reverse request may exempt only the front obstacle calculation while the vehicle
is stationary or moving backward (with the existing 0.05 m/s standstill
tolerance). An existing front TTC latch still observes the configured brake hold,
consecutive valid scans and released L1 before clearing in the reverse context.
Only the forward TTC geometry is exempted. Sensor faults still stop the required
TTC heartbeat, and other brake sources and motor faults remain independent.

Selecting forward invalidates the reverse acknowledgement. Forward propulsion
waits for a valid scan with forward protection restored. Reverse commands are
still subject to deadman, brake arbitration, session, fresh command and manual
direction checks.

**Automatic rear collision protection is unavailable.** The existing scanner has
a 90-degree rear blind sector. The operator must supervise the full rear path and
vehicle sweep before and during reverse movement.
