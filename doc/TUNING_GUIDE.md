================================================================================
ESP Software - Parameter Tuning & Troubleshooting Guide
================================================================================

Purpose
-------
This document is the practical tuning reference for the current codebase.

Scope:
- Inner-loop wheel speed PID tuning
- Outer-loop line-following PID tuning
- Sensor calibration checks
- Race base-speed and BLE `TURN` workflow

Be conservative with gain changes and test at low speed first.

Tools Required
--------------
- USB serial terminal at 115200 (telemetry)
- BLE serial app connected to `Group11` at 9600 (runtime parameter updates)
- Optional: Python + pySerial for logging and plotting

Safety Notes
------------
- Keep wheels off-ground during first PID tests.
- Avoid aggressive gain jumps (`+0.05` to `+0.2` per iteration is usually enough).
- Respect speed limit `MAX_SPEED = 1.2 m/s`.

How Telemetry is Reported
-------------------------
Example (TASK1):
```
[DT:0.050s] Tgt:0.45 0.45 | Real:0.42 0.43 | PWM:0.35 0.38
```

- `DT` = actual control-loop delta time
- `Tgt` = target wheel speeds (m/s)
- `Real` = measured wheel speeds (m/s)
- `PWM` = normalized actuator command (`-1.0..1.0`)

Example (RACE RUN):
```
[RUN][S2S3S4] Pos:0.12 Corr:0.08 Conf:0.41 Side:1 | V(0.50, 0.49) | S6:0.12
```

- `Pos` = line position estimate
- `Corr` = steering correction from outer loop
- `Conf` = front-sensor confidence sum
- `S6` = sixth channel (monitoring only; not used in control)

BLE Command Summary
-------------------
Motion/state:
- `GO`   -> start race in `RACE READY`
- `TURN` -> start full turnaround sequence during `RACE RUN`
- `N`    -> same flag as joystick (advance mode / start from READY)

Inner loop:
- `IP:x.x` -> inner `Kp` (both motors)
- `II:x.x` -> inner `Ki` (both motors)
- `ID:x.x` -> inner `Kd` (both motors)

Outer loop:
- `OP:x.x` -> outer `Kp`
- `OI:x.x` -> outer `Ki`
- `OD:x.x` -> outer `Kd`

Race:
- `RV:x.x` -> base speed (clamped to `<= 1.2`)

Part A - Inner Loop Tuning (TASK1)
----------------------------------
Goal: stable speed tracking with small steady-state error.

Current defaults:
- `Kp=0.5`, `Ki=1.0`, `Kd=0.0`
- output clamp **-1..1** (allows reverse/brake commands)

Procedure:
1. Enter `TASK1` mode.
2. Disable I and D first: send `II:0.0`, `ID:0.0`.
3. Increase `IP` stepwise (`0.2 -> 0.4 -> 0.6 ...`) and observe rise time/overshoot.
4. Pick the highest `Kp` that does not sustain oscillation.
5. Increase `Ki` gradually to remove steady-state bias.
6. Add small `Kd` only if needed to damp residual oscillation.

Acceptance checklist:
- reaches target quickly
- no persistent oscillation
- both motors track similarly

Part B - Sensor Quality Check (TASK2)
-------------------------------------
Goal: verify normalized sensor quality before line tuning.

Procedure:
1. Enter `TASK2` mode.
2. Observe `Norm S1..S6` while moving robot over black/white regions.
3. Confirm active front control channels (S2/S3/S4) show clear contrast.
4. S6 is optional for future use; it does not affect the current follower.

If values are noisy or compressed:
- re-check sensor height/angle
- update calibration in `main.cpp` (`lsensor.set_calibration` loop)
- reduce speed for first race tests

Part C - Outer Loop Tuning (RACE)
---------------------------------
Goal: stable steering without zig-zag or delayed correction.

Current runtime defaults:
- `Kp=1.55`, `Ki=0.02`, `Kd=0.12`

Procedure:
1. Set safe base speed (for example `RV:0.30` to `RV:0.45`).
2. Start from `RACE READY` using `JS_FIRE` or `GO`.
3. Tune `OP` first:
   - too weak cornering -> increase `OP`
   - aggressive weaving -> reduce `OP`
4. Tune `OD`:
   - add damping if response overshoots and hunts
5. Tune `OI` carefully:
   - use small values to correct slow bias
   - too high can cause drift/over-correction

Behavior notes:
- There is **no** separate lost-line recovery state: if confidence drops below
  `track_threshold`, steering is zeroed and the outer PID is reset until the line
  returns. Tune `track_threshold`, speed, and sensor calibration if the robot
  leaves the line often.

Part D - Turnaround Workflow (`TURN`)
-------------------------------------
`TURN` in `RACE RUN` runs `Turn180Controller` (`include/turn_180.hpp`):

1. 1 s calm (motors off)
2. Encoder-based in-place turn (`TURN_180_TARGET_PULSES` in `motor.hpp`; kinematic notes there)
3. 1 s calm
4. Line-align in place: differential speed targets from `LineFollower`, inner PIDs
5. 1 s calm, then filters/PIDs reset and normal tracking resumes

Tunable in code (not BLE):
- `kPwmCmd`, calm durations, `kAlignTimeoutS`, `kAlignCenterHoldS`, `kAlignMaxSpeedMps` in `turn_180.hpp`

If turn quality is poor:
- adjust empirical pulse target / wheel geometry notes in `motor.hpp`
- reduce `kPwmCmd` or align speed cap for gentler motion

Troubleshooting
---------------
- High-frequency jitter around center:
  - reduce `OP` or increase `LineFollowerConfig::center_deadband` in `main.cpp`
- Robot drives straight when line is lost:
  - expected with current follower; slow down or improve sensors
- Inner loop looks good but race unstable:
  - sensor confidence is likely the limiting factor; inspect TASK2 first
- BLE commands not taking effect:
  - verify BLE baud and line endings in app

Quick BLE Session (example)
---------------------------
```
IP:0.55
II:0.80
ID:0.02
RV:0.45
OP:1.40
OI:0.02
OD:0.10
```
================================================================================
