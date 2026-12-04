# EazyLife Delta Robot

Arduino Nano firmware for the 5-servo Delta pick-and-place robot.

## Repository layout

- `openloop/` — standalone open-loop firmware. This is the original motion-upgrade baseline and does not depend on feedback sensors.
- `closed_loop/` — feedback-supervised firmware, feedback calibration utility, servo pulse calibration utility, and closed-loop documentation.
- `eazylife_deltabot.ino` — preserved legacy/original sketch. Kept unchanged as a reference.

## Which firmware should I use?

Start with `openloop/openloop.ino` if you want the simpler open-loop version.
Use `closed_loop/closed_loop.ino` for the feedback-supervisor development version. Feedback is monitor-only until real calibration values are configured; it does not run a competing PID or generate corrective servo pulses.

## Motion profile

Both firmware versions share a seven-phase jerk-limited S-curve planner. It
limits Cartesian velocity, acceleration and jerk while keeping XYZ synchronized
along a straight-line path. The default jerk limit is provisional and must be
validated with the mechanism unloaded and at conservative speed before tuning
upward. Cartesian limits do not automatically guarantee safe individual servo
speeds throughout the Delta workspace.

## Hardware notes

- Arduino Nano (ATmega328P)
- Delta axes A/B/C: D3, D5, D6
- Gripper: D9; wrist: D10
- LCD is disabled by default. In closed-loop mode, A4/A5 are used by axis C feedback, so leave the I2C LCD disconnected.
- Use an external servo supply with common ground. Never power MG996R servos from the Nano 5V pin.

See `closed_loop/docs/closed-loop-feedback.md` for wiring, calibration and supervisor behaviour.

## Build

GitHub Actions compiles both firmware versions and both calibration utilities on every pull request to main.
