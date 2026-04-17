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
- Race base-speed and turnaround workflow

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
[RUN][S2S3S4][TRACKING] Pos:0.12 Corr:0.08 Conf:0.41 Side:1 | V(0.50, 0.49) | S6:0.12
```

- `Pos` = line position estimate
- `Corr` = steering correction from outer loop
- `Conf` = front-sensor confidence sum
- `S6` = look-ahead channel reading

BLE Command Summary
-------------------
Motion/state:
- `GO`   -> start race in `RACE READY`
- `TURN` -> start encoder-based turnaround sequence during race
- `N`    -> request next task/state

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
4. Confirm S6 reacts ahead of front sensors when approaching line features.

If values are noisy or compressed:
- re-check sensor height/angle
- update calibration constants in `main.cpp`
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

Use state info in telemetry:
- frequent `PRE_LOST/LOST` means confidence threshold or speed is too aggressive
- persistent one-side misses usually indicate sensor calibration or mechanical alignment issue

Part D - Turnaround Workflow (`TURN`)
-------------------------------------
`TURN` in RACE triggers:
1. pre-hold (freeze)
2. encoder-based in-place turn
3. settle hold, then resume tracking

If turn quality is poor:
- lower `TURN_PWM_CMD` for precision
- increase settle time before re-entering tracking

Troubleshooting
---------------
- High-frequency jitter around center:
  - reduce `OP` or increase deadband
- Slow line reacquire after lost:
  - raise `recover_steer` or lower speed
- Inner loop looks good but race unstable:
  - sensor confidence is likely the limiting factor, inspect TASK2 first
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
