# TTC Safety V3 simulation profile

V3 is an explicit hardware-disabled profile of the existing TTC node. The
existing profile remains the default. The launch rejects V3 if any physical
driver is enabled or the mode is not switchable. The node also requires
F1TENTH_SOFTWARE_TEST=1, ROS_LOCALHOST_ONLY=1 and an explicit nonzero ROS
domain. There is no calibrated hardware V3 profile in this change.

## Forward envelope

For measured speed v and selected forward request u, let b=max(0,v,u).
With fixture acceleration bound A, latency T, conservative deceleration D
and margin M, required distance is b*T + A*T^2/2 + (b+A*T)^2/(2*D) + M.
The horizon is the greater of that distance and stationary minimum clearance.
The acceleration envelope is a fixture assumption. It requires validation
against physical longitudinal behavior before it can be used on a vehicle.

A rear-axle reference frame and the configured LiDAR transform define an
oriented footprint with measured front/rear extents and width. The nominal
path is a bicycle-model arc at the echoed steering angle. A curvature interval
spans echoed/requested steering with uncertainty. At arclength s, curvature
error of at most delta_k bounds heading error by delta_k*s and translation
error by delta_k*s^2/2. Inflate each sampled box accordingly and include pose
and finite beam spacing padding. The first conservative point/box intersection
gives available arclength. An unknown ray that intersects otherwise
unobserved swept space prevents a clear result. Only finite in-range returns
establish observed range. Initial rear padding alone is outside the forward
guard, but a turn can require additional lateral or rear-side observations.

The simulation tests supply full angular coverage for nominal clearance.
The 270-degree coverage case can fail closed when padded side sweep extends
into blind angles. This is a deployment blocker for those combinations of
footprint, steering, and coverage until measured geometry and sensor coverage
can bound them. The simulation geometry does not quantify the real car's body
occlusions, scan plane visibility, tire slip, or steering deflection.

## Topics

- /drive_mode/forward_intent (String, JSON): [context, nonnegative speed,
  steering], with context containing manager session, direction revision,
  reverse flag, and active arm challenge (zero before driving). This preview
  never reaches the converter.
- /ttc/forward_envelope (String, JSON): the last approved [context, speed,
  steering], or null to revoke it. The manager requires a fresh matching
  context and steering, and a requested speed no higher than the approval.
  Until then it supplies zero propulsion and holds the previously admitted
  steering. Arming also requires an approved stationary envelope.
- /ttc/v3/diagnostics (String, JSON): health fault, active trigger flags,
  latched braking reason, reverse exemption, signed measured speed, requested
  speed, minimum TTC, stopping distance, first-hit clearance, and coverage.
  A clear observed horizon uses clearance_lower_bound_m. Null clearance
  without that bound does not assert clear space.
- /ttc/min_ttc, /ttc/state, /ttc/active and /brake/ttc/current keep their
  established types. The motor arbiter remains the sole final motor publisher.

Conventional TTC and the existing hard stop remain independent. The new sweep
can trigger on one finite return. It does not silently delete isolated points
inside the collision envelope. A single noisy return can cause a conservative
stop; physical filtering or a different sensor requires replay validation.
The guard withholds forward approval when coverage or safety inputs are
unavailable. Existing scan, odometry, permission and brake watchdogs are
preserved. Supervised reverse retains only its existing front exemption, not
automatic rear collision protection.

## Physical deployment prerequisites

Measure the outer footprint including tires, the rear-axle reference and
sensor translation/yaw, scan height, occlusions and LiDAR-to-bumper distance.
Measure commanded-servo versus actual road-wheel angle, rate, backlash and
response with propulsion disabled. Use calibrated ground truth for signed
velocity, steering path error and achievable acceleration. Establish an
approved conservative deceleration bound and scan-to-brake-onset latency
budget under representative loading and surfaces. Controller time alone does
not capture transport, arbitration or actuator delay. Replay representative
stationary and moving scenes and document blind or occluded sweep regions.
The test YAML supplies no verified values for physical deployment.
