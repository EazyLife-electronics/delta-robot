# Delta robot feedback development

This branch extends the merged open-loop firmware without replacing its motion
planner, keypad interface, recording/playback logic, or servo pulse mapping.

## Current implementation

- `feedback.h` samples the three MG996R potentiometer feedback channels.
- Feedback is filtered and converted to a measured angle using per-axis
  endpoint calibration.
- The inverse-kinematics layer supplies each axis' commanded angle to the
  feedback monitor.
- The monitor classifies each calibrated axis as UNCALIBRATED, SETTLING, OK,
  WARNING, FAULT, or SENSOR_ERROR.
- Tracking error is evaluated only after that axis' commanded angle has
  remained stable for 400 ms, reducing false alarms during a moving trajectory.
- Any target change of 0.01 degrees or more restarts the settling timer, so
  slow per-tick trajectories are not mistaken for a stationary target.
- The function LED remains on while a feedback safety fault is latched, even
  when keypad handling updates the FN indicator.
- The playback arrival manager waits for all three calibrated axes to report
  OK before advancing to the next waypoint. It allows the normal 150 ms
  waypoint settle period, then waits up to 3 seconds for feedback-confirmed
  arrival. If the axes do not settle, playback stops and identifies the axis
  with the largest absolute tracking error.
- Live tracking error is maintained during movement for diagnostics, while
  warning/fault classification is deferred until the target has settled.
- Persistent same-direction lag is diagnostic during a moving segment; the
  group HOLD decision is applied at waypoint arrival, not as a mid-segment halt.
  Sensor errors and confirmed settled tracking faults still trigger the safety
  latch. No uncalibrated lag threshold is used to interrupt a moving trajectory.
- If all three axes are not calibrated and have valid targets, the existing
  open-loop waypoint timing is retained.
- Before playback starts, every recorded straight segment is checked at eight
  intermediate Cartesian poses. Repeat mode also checks the closing leg; an
  unreachable sampled path is refused before motion begins. Eight samples are a
  practical preflight, not a continuous collision check or substitute for a
  physical workspace/clearance assessment.
- Playback Pause, Resume and Stop use a configurable 1-second smooth time ramp.
  This scales the existing S-curve clock; it is a software smoothness aid, not a
  certified acceleration/jerk limit or emergency stop.
- The closed-loop sketch uses velocity-mode manual jogging with acceleration/jerk-limited velocity tracking; jog speed is scaled by the existing step-level control. This removes the old 120 ms step-replan pattern. HOME/PARK poses are configurable, and the first jog/record/play request moves slowly from the assumed PARK pose to HOME. Play starts automatically after homing; jogging requires releasing and pressing the jog key again, and FN+Record requires a second press. This is not sensor-based homing; physically park the arm before power-up.
- Servo-demand Serial reports are compiled out by default (`DEBUG_DEMAND 0`) to avoid unnecessary UART activity during motion.
- The monitor does not generate servo pulses and does not run a competing PID.
  The MG996R's internal controller remains responsible for positioning.
- Feedback is disabled by default because endpoint measurements have not yet
  been collected.

## Feedback connections

| Axis | Servo signal | Wiper tap | Pot reference tap |
|---|---:|---:|---:|
| A | D3 | A0 | A1 |
| B | D5 | A2 | A3 |
| C | D6 | A6 | A7 |

The Nano and servo supply must share ground. Never connect a signal above the
Nano's 5 V supply rail. Do not disconnect or modify the servo's internal
potentiometer circuit. Use a genuinely high-impedance buffer/tap so the
feedback connection does not load the servo's internal position-sensing
circuit.

On the classic Arduino Nano (ATmega328P), A6 and A7 are analog-input-only
pins. That is suitable for these feedback channels because they are read only
with `analogRead()`; do not use them as digital inputs or outputs. A4/A5 remain
free for I2C (SDA/SCL), so an LCD can be connected without sharing pins with
Axis C feedback. `ENABLE_LCD` remains 0 by default; set it to 1 when the LCD is
physically connected and ready for testing.

## Calibration procedure

1. Keep the mechanism unloaded or mechanically supported, with the linkage
   clear of obstructions. Confirm the feedback taps are high impedance, share
   ground, and cannot exceed the Nano's 0-5 V input range.
2. Position one servo at a known angle using a separate safe controller. The
   capture utility does not drive servo signal pins.
3. Upload `../../tools/calibrate_feedback/calibrate_feedback.ino` and open Serial
   Monitor at 115200 baud with newline enabled.
4. After the servo has stopped, enter a command such as
   `A MIN 20`. This records 32 ratiometric samples for axis A at the known
   angle of 20 degrees. Repeat with `A MID 90` and `A MAX 150`, using the
   actual safe angles and the same angle convention as IK/servo mapping.
5. Repeat independently for axes B and C. Use `SHOW` to review captured
   points and validation. `CLEAR` erases the current session's captures.
6. The utility checks endpoint span, angle ordering, and (when a midpoint is
   supplied) monotonicity. Review the midpoint linearity deviation; a large
   deviation means a simple two-point linear mapping may not be accurate
   enough and must be investigated before enabling that axis.
7. Copy only the generated `feedbackConfigureAxis(...)` line for a valid
   axis into the main sketch. Do not guess, copy between servos, or enable an
   axis whose wiring or movement is irregular.

Captures are held in RAM and are not saved across reset. The utility is
read-only: it samples the feedback pins but never attaches or commands a
servo. The operator must establish the known servo angle using a separate,
safe method before each capture.

## Current limitation

This is the feedback sensing and tracking-supervision foundation, not yet a
validated closed-loop correction controller. Periodic serial diagnostics are disabled by default (`DEBUG_FEEDBACK 0` in
`closed_loop/config.h`) to avoid UART interrupts disturbing servo pulses. Set
it to 1 when collecting feedback traces; it prints once per second at 115200
baud with raw wiper/reference ADC values, measured angle, commanded angle,
tracking error, and status for each axis. Keep it off for normal motion if
pulse jitter is a concern. Fault-latch and arrival-timeout messages remain available over Serial even when periodic snapshots are disabled. The three axes are sampled in rotation, one axis per 10 ms loop interval
(approximately one fresh sample per axis every 30 ms). It measures following error, reports persistent same-direction lag, and flags
abnormal tracking; it intentionally does not alter the commanded servo
position to chase the measured angle. After real feedback data is collected,
the next stage is to validate the angle mapping and thresholds, then add
carefully limited supervisory response and fault handling.

Do not treat the firmware as mechanically safe until each axis, workspace,
pulse range, and fault response has been physically tested.


## Feedback fault response (development stage)

When at least one calibrated axis reports a confirmed tracking fault or a
sensor error, the sketch latches a safety stop: playback, recording, and
manual trajectory updates are stopped. The three Delta servos are NOT detached;
they retain their last commanded pulse so a loaded mechanism is not deliberately
released. The function LED turns on and Serial/LCD identify the affected axis.
The fault latch currently requires a controller power cycle to clear. Do not
treat this as a certified emergency stop or rely on it as the only protection:
keep the mechanism clear, use a suitable power disconnect, and test initially
with the arms unloaded and low-risk motion limits.

Uncalibrated axes are excluded from automatic fault-stop decisions. Therefore,
this protection becomes active axis-by-axis only after valid calibration has
been entered for that axis.


## Feedback-confirmed playback arrival

Once all three axes have measured calibration and have received valid IK
targets, playback no longer advances solely because the fixed waypoint delay
has elapsed. It waits until all three axes are in the OK band (within the
configured 8-degree warning threshold). The maximum wait is 3 seconds after
the normal waypoint settle interval. If the deadline expires, playback stops,
keeps the servo outputs attached, and reports the axis with the largest
absolute tracking error. This is a supervisory arrival check, not proof that
the tool tip is at the exact Cartesian waypoint; geometric accuracy still
depends on robot geometry and per-servo calibration.

Until all three feedback channels are calibrated, playback retains the
original open-loop timing. The arrival check is therefore enabled only after
complete three-axis calibration and valid commanded targets are present.


## Persistent-lag observation

During motion, each axis' fresh feedback sample updates its live commanded-
minus-measured angle error. If the error remains above the configured warning
band in the same direction for eight consecutive samples for that axis, the
serial diagnostic line adds a `LAGGING/` marker. Since each axis is sampled
approximately every 30 ms, this is roughly a 240 ms persistence observation.
The peak error is also retained in the monitor state for later diagnostics.
The marker clears when the error returns inside the warning band or reverses
direction long enough to restart the persistence count.

The response classifier deliberately does not issue a pulse correction.
`WAIT_FOR_SETTLE` corresponds to a moving/settling or warning state;
`STOP_SENSOR` and `STOP_TRACKING` identify conditions already handled by the
existing safety latch. The labels give us evidence to review after hardware calibration: whether lag is
repeatable, which axis exhibits it, its direction, and how large it becomes.
Only after collecting real movement traces should we decide whether a bounded
supervisory correction is justified.


## Synchronized recovery decision

The feedback module now provides a group-level decision for the three Delta
axes:

- `OPEN_LOOP`: complete feedback calibration/targets are not available, so
  the existing open-loop waypoint timing is retained.
- `CONTINUE`: all calibrated axes are reporting acceptable tracking.
- `HOLD`: at least one axis is still settling, has a warning, has persistent
  same-direction lag, or has not yet supplied a valid sample. Playback keeps
  the current waypoint active rather than advancing to the next action.
- `STOP_SENSOR` / `STOP_TRACKING`: a sensor or confirmed tracking fault is
  present. The existing safety supervisor handles these conditions.

This is a coordinated wait policy, not an active recovery movement. The
servos continue to receive the existing trajectory commands and their own
internal controllers remain in charge. If the group does not reach the OK
condition before the existing arrival timeout, playback stops and reports the
axis with the largest measured tracking error. No axis is commanded to push
harder or independently chase another axis.


## Two-point and three-point angle mapping

The feedback manager supports both calibration forms. Two-point calibration
uses one linear mapping between the measured minimum and maximum positions.
Three-point calibration uses two linear segments (MIN-to-MID and MID-to-MAX),
which can better represent a modest nonlinear potentiometer/servo response.
The calibration wizard prints both configuration forms when a valid midpoint
has been captured. Prefer the three-point line when all three measurements are
valid; the midpoint must lie strictly between the endpoint ratios and angles.


## Hardware commissioning checklist

A successful compile is not proof of safe or accurate movement. Before increasing speed:

1. Keep the mechanism unloaded or mechanically supported and clear of obstructions. Verify the external servo supply, common ground, and safe Nano input voltages.
2. Use `tools/calibrate_servos/calibrate_servos.ino` to characterize each servo individually. Record actual neutral pulse and pulse-per-degree values; do not copy assumed values between servos.
3. Measure the actual Delta geometry (base/platform radii and upper/lower arm lengths) and replace provisional geometry constants only with measured values.
4. Capture MIN/MID/MAX feedback points independently for axes A, B and C. Enable an axis only after its wiring, monotonicity and angle mapping have been checked.
5. Confirm the arm is physically at the configured PARK pose before powering the servos. HOME/PARK is assumed-position homing, not a Cartesian position measurement.
6. Start at speed level 0 with `DEBUG_DEMAND 0`, `DEBUG_FEEDBACK 0`, and the feedback channels on A6/A7 while A4/A5 remain available for I2C. Keep the LCD disabled until it is physically connected and tested. Observe for unexpected motion, vibration, pulse jitter and tracking warnings.
7. Run a repeatability test: command the same 10 reachable points for 20 cycles and record the measured final position at each point. Compare repeatability separately from absolute geometric accuracy.
8. Increase speed and acceleration gradually only after low-speed results are stable. Enable Serial diagnostics only for controlled trace collection, then turn them off for normal motion.

Workspace samples, feedback thresholds and S-curve settings are development safeguards, not certified mechanical limits. Keep an independent means of removing servo power available.
