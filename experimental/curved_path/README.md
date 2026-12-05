# Experimental curved-path work

This directory preserves the disconnected curved-playback prototypes and their design notes. Neither firmware includes these headers, and the Arduino workflow does not compile them as part of the active firmware.

- `CURVED_PATH_PLANNER.md` documents geometry, arc-length mapping, dynamics, reachability and AVR resource blockers.
- `openloop/` and `closed_loop/` contain matching experimental copies of `corner_blend.h`, `path_sampler.h` and `arc_length_lookup.h`.

Do not connect these helpers to playback until the documented curvature speed cap, joint-space demand analysis, preflight/runtime validation, memory budget and Nano execution-time checks are complete. The active firmware retains straight-line S-curves and explicit stops at corners.