# Shared calibration and diagnostic tools

These sketches are independent Arduino Nano utilities shared by the open-loop and closed-loop firmware.

- `calibrate_feedback/` is read-only: it samples the MG996R feedback potentiometer taps and prints measured calibration points. It never attaches or commands a servo.
- `calibrate_servos/` attaches and commands one selected servo at a time using serial pulse commands. Use an unloaded, mechanically clear setup and conservative pulse values.

Build each sketch from its own folder. The IK benchmark uses the active open-loop kinematics header; when compiling it manually with Arduino CLI, add `--build-property compiler.cpp.extra_flags="-I<repo>/openloop"`. The repository workflow supplies this include path automatically.
- `ik_benchmark/` runs a bounded XYZ grid through `deltaIK()` and reports average/maximum execution time. It does not attach servos or measure `moveToXYZ()` output/feedback overhead. Upload with the servo supply disconnected.
