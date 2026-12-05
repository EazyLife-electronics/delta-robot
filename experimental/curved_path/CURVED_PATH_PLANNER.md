# Experimental curved playback planner — design and implementation constraints

## Status

This is an experimental design notebook. Its helper headers live under
`experimental/curved_path/{openloop,closed_loop}/` and are deliberately excluded
from both firmware builds. Current firmware uses straight-line, rest-to-rest
S-curves and explicit stops at corners. No curved playback is enabled.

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

## Arc-length approximation: offline accuracy check

An offline numerical comparison was run against high-accuracy numerical
integration of the quadratic Bezier speed function. A host-side prototype of
the adaptive midpoint-refinement rule was also exercised on representative
and demanding shapes. This validates the numerical approach at prototype
level, not the compiled AVR implementation. Five representative
planar shapes were checked: a symmetric 90-degree bend, a shallow bend, a
tight U-like bend, an asymmetric high-curvature bend, and a near-stationary
parameter case. The test compared both total-length underestimation and the
maximum normalized distance-mapping discrepancy over 201 requested progress
fractions. These are mathematical test cases, not measurements from the robot
and not an exhaustive bound for every possible control-point arrangement.

| Fixed chord subdivisions | Largest total-length underestimation in these cases | Largest normalized mapping discrepancy |
| ---: | ---: | ---: |
| 16 | 0.0984% | 0.1953% |
| 32 | 0.0246% | 0.0489% |
| 64 | 0.00615% | 0.0122% |
| 128 | 0.00154% | 0.00304% |

The current 16-chord method is acceptably small for a geometry prototype, but
the test shows that total-length error alone understates the error in the
distance-to-parameter mapping. Near a low-speed parameter region, equal steps
along the chord table can still produce a larger normalized arc-distance
discrepancy.

Do not simply increase the subdivision count without measuring Nano execution
time. The current sampler recomputes curve chords during each sample; moving
from 16 to 64 subdivisions would multiply that part of the per-sample work by
four. A better next design should compare a bounded adaptive subdivision
strategy with a compact cumulative-length lookup for only the active curve,
and measure SRAM, stack, and worst-case execution time on the ATmega328P.
Any selected tolerance must be stated as a numerical design target, not as a
safety guarantee. Playback remains disconnected until this work and the
reachability/dynamics checks are complete.


## Active-curve arc-length lookup design comparison

The current implementation is a useful baseline, but it rebuilds the chord
walk on every sample. The next design should build an arc-length table once
when a curve becomes active, then reuse it until the curve is exited. Only the
active curve's table is resident; do not allocate one table per recorded
waypoint.

Three candidates were evaluated at the architecture level:

| Candidate | Per-sample work | Active-curve storage on AVR (approx.) | Main trade-off |
| --- | --- | ---: | --- |
| Recompute fixed 16 chords (current) | Up to 16 Bezier evaluations and 16 3D chord lengths/square roots, then one final Bezier evaluation | 0 bytes | Lowest RAM, repeated expensive work |
| Uniform 16-interval cumulative lookup | Search up to 16 cumulative distances, interpolate uniform t, evaluate one Bezier point | 17 floats = 68 bytes | Small predictable table; same fixed geometric resolution as current |
| Adaptive cumulative lookup | Search up to 16 stored nodes, interpolate between stored t values, evaluate one Bezier point | 17 pairs of floats = 136 bytes | More nodes where curvature demands them; bounded error target, higher RAM |

These figures count table payload only. They exclude the curve geometry already
held by `CartesianPathSegment`, counters, alignment, and temporary variables.
On AVR, `float` is 4 bytes. The adaptive design could store each t as a byte
instead of a float (about 85 bytes total for 17 nodes), but quantizing t adds
another approximation that must be included in the numerical error tests.
Do not adopt that optimization without validating it.

### Recommended direction

Prototype the adaptive cumulative lookup first, with a hard maximum of 16
intervals / 17 nodes and a documented subdivision criterion. Build the table
once when activating a curve, using an iterative bounded algorithm (no heap
allocation and no unbounded recursion). Each stored node contains its Bezier
parameter and cumulative chord distance. Sampling locates the two cumulative
distances surrounding the requested local distance, interpolates t, then
evaluates the quadratic once.

The subdivision criterion must measure curve flatness against its chord (or
compare a parent chord with its two child chords), rather than allocating a
fixed number of nodes without regard to geometry. If the error target cannot
be met before the 16-interval cap, mark the curve unsupported and fall back to
the existing explicit-stop playback path. A cap is a resource bound, not a
guarantee that every curve passes.

### Required offline comparison before implementation

Use the same representative curves and high-accuracy integration reference
from the previous section, then add more extreme valid control-point cases.
For each candidate, record:

- maximum absolute and normalized total-length error;
- maximum distance-to-parameter mapping error over dense progress samples;
- worst-case number of curve evaluations, square roots and table comparisons;
- maximum node count and exact table bytes;
- behaviour when the node cap is reached or a segment is nearly degenerate.

The adaptive prototype was compared with high-accuracy integration at 201
normalized progress samples. With both tolerances set to 0.1 mm, a representative
90-degree quadratic accepted at 15 nodes with approximately 0.0816% total-length
error and 0.0558% maximum normalized mapping error. A shallow quadratic accepted
at 5 nodes with approximately 0.0406% length error and 0.0461% mapping error.
More demanding high-curvature/asymmetric cases exceeded the 17-node cap and
were rejected. These are host-side prototype observations, not a formal error
bound, an exhaustive curve survey, or measurements from the Nano. The actual
C++ helper still requires a dedicated numerical harness before integration.

The adaptive method should also be compared against the 16-interval uniform
lookup, not only against the current recompute-every-sample implementation.
Accuracy must be checked at requested scalar distances, not merely at table
nodes. The current helper's midpoint flatness/balance tests are heuristic
refinement criteria, not a guaranteed global error bound.

### ATmega328P execution and SRAM measurement plan

A host-side operation count is useful for rejecting obviously expensive
approaches, but it is not a substitute for Nano timing. Add a compile-only
benchmark harness or a dedicated diagnostic sketch that can build a table,
sample it repeatedly, and measure elapsed micros with `micros()`. Measure
table construction separately from steady-state sampling, and report the
maximum observed sample time over a fixed large iteration count. Keep serial
printing outside the timed region.

Also capture the compiler's static SRAM estimate and inspect stack headroom.
The adaptive lookup's table must be a single active-curve workspace, reused
for the next curve. If its worst-case storage or execution cost is not
acceptable alongside the existing event buffer, reject it rather than
increasing the event buffer or allocating a second path array.

No measured Nano timing or SRAM result exists yet. The values above are
structural estimates only. This analysis does not authorize playback
integration; workspace/IK preflight, adjacent-trim overlap checks, and
curvature-aware dynamics remain separate blockers.

## Current adaptive helper review notes

The draft helper now uses the lookup arrays themselves as insertion-based
refinement workspace, so it does not need a separate temporary subdivision
stack. The two firmware copies must remain byte-for-byte identical. Invalid
lookup/sample inputs return without producing a motion sample; the sampler
initializes output coordinates to the curve start on those failure paths.
The helper remains isolated and is not used by playback. Tolerance values must
be finite and positive. The 17-node limit is a hard resource cap; reaching it
rejects the curve.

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
   experimental `path_sampler.h` copies under `experimental/curved_path/`
   support caller-owned ordered line/quadratic segments, join-continuity checks,
   and a fixed 16-chord quadratic arc-length approximation. They allocate no
   heap memory and are not connected to playback. The 16-chord approximation is bounded but not an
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