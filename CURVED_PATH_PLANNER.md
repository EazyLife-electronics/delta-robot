# Curved playback path planner — design and implementation constraints

## Status

Architecture and path-sampler groundwork in progress. The current firmware still uses straight-line,
rest-to-rest S-curves. The quadratic corner helper in each firmware folder is
geometry groundwork and is not enabled by playback.

The scalar seven-phase distance profile has now been extracted into
`openloop/distance_scurve.h` and `closed_loop/distance_scurve.h`. The existing
`motion.h` modules are thin Cartesian adapters around that profile. This is a
structural refactor only: straight-line interpolation, timing inputs, endpoint
rest conditions, and playback behaviour are intended to remain unchanged.

## Required behaviour

A future playback planner may blend only consecutive EVENT_MOVE records.
The following are hard path boundaries and must remain stop-and-settle events:

- EVENT_GRIP and EVENT_WRIST actions;
- the initial recorded pose / initial positioning move;
- the final move in a recording;
- playback repeat boundaries;
- pause, stop, invalid-path and closed-loop supervisor fault boundaries.

The event buffer is the source of truth. Planning must not rewrite recorded
coordinates or reorder events. If a candidate path cannot be validated, retain
the current explicit-stop playback behaviour for that path.

## Geometric construction

For each eligible interior waypoint P with previous point A and next point B:

1. Calculate normalized incoming and outgoing directions.
2. Reject duplicate/near-duplicate segments, near-straight points and
   near-reversals.
3. Choose a trim distance from an explicit configuration value. It must never
   be silently inferred from speed or presented as a measured safe radius.
4. Construct the entry and exit points on the adjoining segments.
5. Use a quadratic Bezier from entry through P to exit.
6. Check that trims on adjacent corners do not overlap on their shared line.
   If they overlap, reject the affected blend rather than shortening the
   original recorded move unpredictably.

The trim distance is not the same thing as the curve's minimum radius.

## One scalar trajectory over a composite path

The desired path is a sequence of straight portions and quadratic corner
portions. A single scalar distance trajectory must run over the complete
composite path, starting and ending at rest. Mapping scalar distance to
Cartesian XYZ keeps the path timing synchronized; planning each corner as a
separate rest-to-rest move would still stop at every corner and would not
provide continuous blending.

The S-curve planner therefore needs to be separated into two layers:

- a scalar seven-phase jerk-limited distance profile;
- a path sampler that maps distance along the composite geometry to XYZ.

Straight portions use linear interpolation. Quadratic portions need an
arc-length approximation and an inverse arc-length lookup so equal increments
of scalar distance produce approximately equal Cartesian travel. A Bezier
parameter t is not proportional to distance on a quadratic curve and must not
be used directly as the S-curve position.

## Reachability and runtime checks

Before playback starts a candidate blended run:

- validate every straight/curve join;
- sample every curve densely enough for a practical screening pass;
- run workspace and inverse-kinematics checks on all screening points;
- reject the entire proposed blended run if any check fails.

Screening is not a mathematical proof that every point between samples is
reachable. Every actual servo command must still pass the existing moveToXYZ()
workspace and IK guard. A failed runtime check must stop the motion using the
existing safe stop path; it must not skip to the next sample.

## Cartesian and joint-space dynamics

A jerk-limited scalar profile only bounds tangential motion. On a curved path,
normal acceleration depends on speed and curvature; total Cartesian jerk also
contains curvature-related terms. Consequently, the scalar jerk setting alone
does not prove that the complete 3D motion obeys the configured Cartesian
acceleration and jerk limits.

The planner must account for curvature when selecting speed and acceleration,
or conservatively reject a curve that cannot be bounded. The current path
sampler does not perform curvature-based speed limiting. It must not invent
joint velocity, acceleration or jerk safety limits. Existing servo-demand
telemetry is a diagnostic estimate of commanded IK setpoints, not measured
shaft motion and not a validated safety threshold.

No automatic correction or more aggressive servo pulse command is permitted
as part of path planning. The MG996R internal controller remains responsible
for position tracking; closed-loop feedback remains supervisory until actual
calibration and physical traces justify any further control strategy.

## Nano memory and execution budget

The ATmega328P has limited SRAM. Do not duplicate the full event buffer into a
large array of path objects or store a dense XYZ table for every curve.
Prefer compact per-run metadata and calculate local geometry from the existing
event records. Measure static SRAM use and stack headroom in the build before
enabling the feature. Any arc-length lookup storage must have a documented,
bounded memory cost.

The planner must remain nonblocking: no delay(), no busy waits, and all
playback sampling must continue to use the existing millis() scheduler.

## Implementation sequence

1. [In progress] Extract a scalar distance S-curve planner without changing
   existing straight-line behaviour. The reusable profile module and Cartesian
   adapter are now separated; CI and regression checks are pending.
2. [Implemented as an isolated helper; integration pending] Add a composite
   path sampler for line + quadratic portions, with arc-length mapping. The
   new `path_sampler.h` in both firmware folders supports caller-owned ordered
   line/quadratic segments, join-continuity checks, and a fixed 16-chord
   quadratic arc-length approximation. It allocates no heap memory and is not
   connected to playback. The 16-chord approximation is bounded but not an
   exact arc-length solution; its accuracy and runtime cost need offline and
   hardware-oriented validation before playback use.
3. Add a bounded preflight validator for workspace/IK reachability and
   adjacent-corner trim overlap. Segment continuity is checked by the helper,
   but reachability and trim-overlap planning are not implemented yet.
4. Integrate one eligible corner in playback behind a disabled-by-default
   configuration switch.
5. Extend to multiple corners only after memory, compile and mathematical
   checks pass.
6. Preserve a zero-trim / invalid-geometry fallback to existing straight
   playback.
7. Run all Arduino CI targets. Hardware tests later must begin with unloaded
   mechanism, conservative speed and acceleration, and verified feedback
   calibration; no provisional software value is a validated physical limit.

## Acceptance criteria

- Open-loop and closed-loop implementations use the same path geometry and
  scalar timing logic.
- All action boundaries and initial/final stops are preserved.
- The recorded event array remains unchanged.
- A path is rejected before motion if preflight validation fails.
- Every actual output point passes runtime IK/workspace validation.
- Scalar distance is arc-length mapped, not Bezier-parameter mapped.
- No blocking delays or new unvalidated joint-space limits are introduced.
- Existing straight playback remains the fallback and regression baseline.