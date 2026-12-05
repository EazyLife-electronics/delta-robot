# Shared calibration tools

These sketches are independent Arduino Nano utilities shared by the open-loop and closed-loop firmware.

- `calibrate_feedback/` is read-only: it samples the MG996R feedback potentiometer taps and prints measured calibration points. It never attaches or commands a servo.
- `calibrate_servos/` attaches and commands one selected servo at a time using serial pulse commands. Use an unloaded, mechanically clear setup and conservative pulse values.

Build either sketch from its own folder. The repository Arduino workflow compiles both utilities alongside both firmware variants.