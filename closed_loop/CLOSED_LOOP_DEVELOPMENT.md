# Closed-loop development notes

The repository keeps separate `openloop/` and `closed_loop/` firmware. The closed-loop
sketch adds a monitor-only feedback supervisor while preserving the open-loop baseline.

## Current foundation

- `tools/calibrate_feedback/calibrate_feedback.ino`: read-only sensor inspection.
- `closed_loop/feedback.h`: monitor-only feedback supervisor foundation.
- Shared seven-phase jerk-limited S-curve motion planner and inverse
  kinematics remain the source of commanded motion.

## Feedback wiring

| Axis | Servo signal | Pot wiper tap | Pot reference tap |
|---|---:|---:|---:|
| A | D3 | A0 | A1 |
| B | D5 | A2 | A3 |
| C | D6 | A6 | A7 |

Use only high-impedance taps. Do not disconnect or bypass the servo's internal
potentiometer. Nano ground and servo supply ground must be common. Never allow
an analog input to exceed the Nano's 0–5 V range.

A6/A7 are analog-input-only pins on the classic ATmega328P Nano and are suitable
for analog feedback reads. A4/A5 remain available for the I2C LCD; LCD support
is disabled by default until physically connected and tested.

## Calibration procedure

1. Keep the mechanism unloaded or mechanically supported, with the linkage
   clear of obstructions. Verify high-impedance feedback taps, common ground,
   and safe 0-5 V Nano input levels.
2. Position one servo at a known angle using a separate safe controller.
   The capture utility itself never drives servo signal pins.
3. Upload `tools/calibrate_feedback/calibrate_feedback.ino`. Open Serial
   Monitor at 115200 baud with newline enabled.
4. Capture known positions with commands such as `A MIN 20`, `A MID 90`,
   and `A MAX 150`. Replace these example angles with the actual safe angles
   used and keep the same angle convention as the IK/servo mapping.
5. Repeat independently for B and C. Use `SHOW` to review the results and
   `CLEAR` to reset a capture session.
6. Check endpoint span and midpoint monotonicity. When MIN, MID and MAX are
   valid, prefer the generated `feedbackConfigureAxis3Point(...)` line. It
   maps angle in two linear segments through the measured midpoint. If only
   MIN and MAX were captured, use the two-point `feedbackConfigureAxis(...)`
   line. Do not assume servos have identical potentiometer direction or calibration.
7. Captures are RAM-only and must be recorded externally before reset.

## Supervisor behaviour

The module is integrated into `closed_loop/` and remains deliberately monitor-only:
- `feedbackBegin()` is called during setup and `feedbackUpdate(millis())` runs in the main loop.
- `moveToXYZ()` passes each IK target to `feedbackSetTarget()`.
- 100 Hz total scheduler, one axis sampled per update (each axis about 33 Hz).
- Filtered ratiometric sensor readings.
- Per-axis target and measured-angle comparison.
- Warning and persistent tracking-error fault states.
- No external PID and no corrective servo pulses yet.

The three channels remain uncalibrated and disabled by default until real
endpoint measurements are entered. Once calibrated, the integrated supervisor
classifies tracking, coordinates waypoint arrival, and latches a stop for
confirmed sensor/tracking faults. It does not generate corrective servo pulses
or run a competing PID. Any active correction layer will be considered only
after measured calibration and physical tests.

The original root-level sketch is preserved as the legacy reference; the
integrated development firmware is in `closed_loop/`.

## Motion profile

Both firmware versions use the same seven-phase jerk-limited S-curve planner.
The planner limits Cartesian velocity, acceleration and jerk, automatically
shortens phases for short moves, and uses one shared scalar path so X, Y and Z
remain synchronized along a straight line. The current 1200 mm/s^3 jerk value
is a provisional software starting limit, not a physically validated setting.
Servo-axis demands still depend on Delta inverse kinematics and must be checked
during unloaded, low-speed commissioning before increasing motion limits.


## Calibration mapping

The supervisor supports two-point linear calibration and three-point
piecewise-linear calibration. Three-point mapping uses the measured midpoint
to compensate for modest nonlinearity in the potentiometer/servo relationship.
The capture utility prints a ready-to-copy configuration call for either
method when the captured points pass validation.

## Playback waypoint handling

The playback scheduler coalesces only consecutive movement events that lie
forward on the same straight line within a tight 0.12 mm cross-track tolerance.
The initial recorded pose remains a separate positioning move. Any gripper or
wrist event, reversal, or non-collinear point ends the run. Original event
records are not altered; the planner targets the last point in the eligible
run with one jerk-limited S-curve. Each run still starts and ends at rest, and
closed-loop arrival supervision is applied at the resulting segment endpoint.

This reduces redundant stops on straight runs without corner cutting. The
experimental helper at `../experimental/curved_path/closed_loop/corner_blend.h`,
with the matching path sampler and arc-length lookup, constructs and screens
quadratic Bezier fillets. These headers are outside the active firmware folder
and are not included by playback.

The helper is not yet called by playback. The current S-curve planner is
straight-line only; enabling a curve requires arc-length path sampling,
continuous runtime IK checks, and a curved-path joint-demand strategy. Until
that complete planner is implemented, playback deliberately retains explicit
stops at corners and action events.

## Joint-space demand monitoring

Both firmware versions estimate peak commanded servo-axis velocity, acceleration,
and jerk from successive inverse-kinematics setpoints during each Cartesian move.
Command-demand reports are disabled by default (`DEBUG_DEMAND 0` in `closed_loop/config.h`); enable them only when collecting traces because UART activity can disturb servo pulses. Periodic feedback snapshots, safety-stop messages and arrival-timeout diagnostics are separately controlled by `DEBUG_FEEDBACK 0`. These estimates are not measurements of actual shaft motion or validated MG996R limits. No movement is automatically slowed or rejected by the demand monitor; compare any collected traces with measured servo capability during unloaded commissioning.
