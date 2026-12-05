# EazyLife Delta Robot

Arduino Nano firmware for the 5-servo Delta pick-and-place robot.

## Repository layout

- `openloop/` — standalone open-loop firmware. This is the original motion-upgrade baseline and does not depend on feedback sensors.
- `closed_loop/` — feedback-supervised firmware and closed-loop documentation.
- `tools/` — shared feedback-capture, servo-pulse calibration and Nano IK timing utilities.
- `experimental/curved_path/` — disconnected curved-path research helpers and design notes; not included in firmware builds.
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


## Home, park and the first move (open loop)

Open loop cannot read where the arm really is, so the firmware leaves the servos
unpowered by pulses until the first real command, and then moves slowly. This is an
assumed-position procedure, not sensor-based homing: if the arm is moved while unpowered,
physically return it to PARK before the next power-up:

- `PARK_*` in `openloop/config.h` is the tip pose the arm is **assumed** to be in at
  power-up. Put the arm in that pose before switching the servo supply on. The first
  pulse sent is exactly that pose, so a correctly parked arm does not move.
- `HOME_*` is the working pose. The first jog, record or play command makes a slow
  S-curve move from PARK to HOME (jog is blocked until it finishes; the FN LED is on).
  If PARK equals HOME (the default) this step is instant.
- Hold **Z + z** together for 1 s to go to HOME at any time. Hold **X + x** for 1 s to
  go to PARK before cutting power. **Stop** aborts either move. Goto paths are checked
  at eight intermediate poses before motion begins.
- FN+Record and Play also home first if the arm has not been homed yet. Play starts
  automatically after homing; for jogging, release the key after homing and press it
  again. FN+Record requires a second press after homing completes.
- Playback checks each recorded straight segment at eight intermediate poses before
  starting. Repeat mode also checks the return leg to the first pose. If any sampled pose
  is outside the reachable workspace, playback is refused.
- Playback Pause and Stop use a configurable 1-second smooth time ramp instead of
  freezing the commanded path immediately. The ramp is a software aid, not a certified
  acceleration/jerk limit or emergency stop; commission at low speed and keep the servo
  supply accessible for emergency power removal.

## Joint-space demand monitoring

Both firmware versions estimate peak commanded servo-axis velocity, acceleration,
and jerk from successive inverse-kinematics setpoints during each Cartesian move.
These are finite-difference command-demand estimates, not measurements of actual shaft
motion and not validated MG996R limits. They are intended to reveal how the
Delta geometry transforms a smooth Cartesian path into individual joint demands.
Reports are compiled out by default (`DEBUG_DEMAND 0` in both firmware configs); enable
that flag only when collecting traces because UART activity can disturb servo pulses.
Closed-loop periodic feedback snapshots are separately controlled by `DEBUG_FEEDBACK 0`.
In both firmware folders the monitor is compiled out by default (`DEBUG_DEMAND 0` in each `config.h`); set it to 1 only when collecting traces because UART activity can disturb servo pulses. In `closed_loop/`, periodic feedback snapshots are separately controlled by `DEBUG_FEEDBACK 0`. No movement is automatically slowed or rejected by the demand monitor. Do not treat its output as a certified safe operating envelope; compare it with measured servo capability and feedback traces during unloaded commissioning.

## Playback waypoint handling

Consecutive recorded movement points are coalesced only when they remain
forward and collinear within 0.12 mm. The first recorded pose is still handled
as its own positioning move. Gripper/wrist events and non-collinear movement
points terminate a coalesced segment, so action locations and corners remain
explicit stop points. The event buffer is never modified; playback simply
plans one S-curve to the last point in a qualifying straight run.

This first optimization removes redundant stops on straight runs. The disconnected corner-blend, path-sampler and arc-length lookup prototypes have been moved to `experimental/curved_path/`. They remain geometry/planning groundwork only and are not included by either firmware build. Eight-point screening is not proof that every point on a continuous curve is reachable; curvature-aware speed limits, joint-demand bounds, Nano timing/SRAM measurements and runtime checks remain unresolved. Playback therefore keeps its current stop-at-corner behaviour.

## Hardware notes

- Arduino Nano (ATmega328P)
- Delta axes A/B/C: D3, D5, D6
- Gripper: D9; wrist: D10
- Closed-loop feedback uses A0/A1 (axis A), A2/A3 (axis B), and A6/A7 (axis C). On the classic ATmega328P Nano, A6/A7 are analog-input-only, which is suitable for `analogRead()` feedback. A4/A5 remain free for I2C LCD use; LCD support remains disabled by default until physically connected and tested.
- Use an external servo supply with common ground. Never power MG996R servos from the Nano 5V pin.

See `closed_loop/docs/closed-loop-feedback.md` for wiring, calibration and supervisor behaviour.

## Build

GitHub Actions compiles both firmware versions and all standalone utilities in `tools/` on every pull request to main.
