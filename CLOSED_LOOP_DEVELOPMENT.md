# Closed-loop development notes

This branch is based on the merged `delta_openloop/` firmware. The existing
open-loop sketch remains unchanged while feedback is developed and validated.

## Current foundation

- `tools/calibrate_feedback/calibrate_feedback.ino`: read-only sensor inspection.
- `delta_openloop/feedback.h`: monitor-only feedback supervisor foundation.
- Existing quintic motion planner and inverse kinematics remain the source of
  commanded motion.

## Feedback wiring

| Axis | Servo signal | Pot wiper tap | Pot reference tap |
|---|---:|---:|---:|
| A | D3 | A0 | A1 |
| B | D5 | A2 | A3 |
| C | D6 | A4 | A5 |

Use only high-impedance taps. Do not disconnect or bypass the servo's internal
potentiometer. Nano ground and servo supply ground must be common. Never allow
an analog input to exceed the Nano's 0–5 V range.

A4/A5 are the I2C pins on the classic Nano. Keep the LCD disabled while they
are used for axis C feedback.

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
6. Check endpoint span and midpoint monotonicity/linearity. Copy the generated
   `feedbackConfigureAxis(...)` line only for a valid axis. Do not assume
   servos have identical potentiometer direction or calibration.
7. Captures are RAM-only and must be recorded externally before reset.

## Supervisor behaviour

The module is integrated into `delta_openloop/` and remains deliberately monitor-only:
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
integrated development firmware is in `delta_openloop/`.
