# Encoder-balanced forward calibration

The manager's **Linear Calibration Test** prompts for 0.10–5.00 encoder metres
(default 1.00 m). It commands forward motion while using the individual left and
right wheel positions from `/joint_states` to reduce unequal wheel travel. It
does not start another driver or modify EKF settings.

For the physical robot, select calibration mode, reset and explicitly arm using
the existing GUI controls. Start recording before the test. The existing motion
confirmation remains required. The routine reads wheel radius, wheel base, joint names and
encoder visualization/odometry signs from the running `/generic_motor_driver`
parameter service. Unsupported signs or unavailable parameters inhibit motion.
It uses `/cmd_vel_calibration`, never `/drive/cmd_vel`, and requires fresh ARMED
calibration authority status throughout the run.

After two seconds of settled feedback, average forward encoder travel determines
the endpoint. The controller uses the wheel speed difference to project the
travel gap 0.30 s ahead at startup and up to 0.40 s once both wheels roll.
The larger of the measured and projected gap magnitudes sets the slowdown
from 5 to 12 mm. When the measured gap exceeds 2 mm, the forward command
can increase by only 0.05 m/s per second, compared with 0.15 otherwise.
During forward travel the leading
wheel retains at least 25% of the current linear command. Stops still take
precedence and neither wheel is commanded to reverse.

At maximum correction, the linear command cap is 0.12 m/s while either wheel
is rolling at 0.02 m/s or faster. As both wheels slow, the cap rises gradually
to 0.21 m/s at rest. The normal acceleration ramp and endpoint slowdown still
apply. These are provisional settings based on the December 15 stall and
simulated wheel response. Actual wheel speed depends on the load.

In the 16:36 recording, the left wheel led by 12.4 mm. The previous logic
held the left/right motor command magnitudes at 0/180 until the progress
timeout. With the same stationary encoder samples the new logic ramps to
approximately 120/300. This offline comparison checks the command calculation.
It cannot establish how much force the robot needs to resume moving.

In the 16:46:50 recording, the right wheel initially trailed by 13.3 mm.
It caught up, then led by 20.8 mm at the stop. At 4.00 s after motion commands
started, the gap was only 0.21 mm and still closing. The recorded commands
favored the right wheel by 0.036 m/s. On the same encoder samples, the revised
commands favor the left wheel by about 0.007 m/s. Replaying fixed inputs only
tests the commands. Wheel travel under those commands needs a physical test.

While both wheels roll, the controller discounts recent steering corrections
that may still be taking effect. It learns a drag correction only when the
projected gap retains the same sign and at least 60% of its measured magnitude.
This trim starts at zero each run, is limited to ±0.08 m/s and decays rapidly
when it would favor the predicted leader. The overall correction remains
limited to ±0.09 m/s per wheel and the angular command limit still applies.
On December 15, the right encoder led by 20.5 mm at the 2 m test abort
and trailed by 20.6 mm at the 1 m test abort. A fixed right-wheel boost
could worsen the first case. These gaps do not identify the mechanical cause.

Measured wheel speed targets at most 0.08 m/s with a lower target near the
endpoint. The controller limits the linear input to 0.25 m/s and the angular
input to 0.35 rad/s, preserving current authority limits. Actual
speed can be lower because the driver/controller velocity scale is provisional.
These are engineering defaults, not measured stopping guarantees.

The routine sends zero and requests drive disarming on completion, abort,
SIGINT or SIGTERM. It does not arm/reset itself. Missing/stale/repeated/invalid
encoder feedback, authority loss, wheel travel mismatch over 2 cm, reverse
travel over 5 mm, encoder jumps over 3 cm per update, measured speed over
0.20 m/s, lack of 2 mm progress in the lesser wheel distance for five seconds,
and a finite overall timeout abort the run. Final coast travel is logged.
Final overshoot over 3 cm
or mismatch over 2 cm fails the run. Unacknowledged disarming is reported as a
failure. Stop/disarm remains available through the GUI.

Equal encoder travel can still produce heading changes through slip,
effective wheel-size differences or mounting errors. This
routine has no independent collision monitor. Existing operator clearance and
independent stopping requirements apply. Measure physical start/end displacement
and heading independently. Do not treat reaching one encoder metre as proof of
one physical metre. **Analyze Linear Test** now prompts for the independently
measured physical distance instead of assuming 2 m. Start/finish messages and the
selected target event are captured by an active recording.

Software validation uses synthetic unequal motor response and private-domain ROS
mock feedback. This does not establish physical straightness or stopping distance.
The GUI launches a fresh calibration process for each test. A manager that
already shows the distance prompt will pick up this controller change on the
next test.
