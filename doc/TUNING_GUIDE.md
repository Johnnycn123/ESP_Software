================================================================================
ESP Software - Parameter Tuning & Troubleshooting Guide
================================================================================

Purpose
-------
This document consolidates all parameter tuning & calibration steps for the project.
It is the single source of truth for:
- Motor (inner loop) PI tuning
- Line-following (outer loop) PID tuning
- Race-mode velocity configuration
- Sensor calibration and telemetry interpretation

Be conservative when changing gains. Always test before full-speed track runs.

Tools Required
--------------
- USB Serial terminal (115200) for telemetry output
- BLE terminal app (connected to device "Group11") for live parameter updates (9600)
- BLE terminal app - 'Serial Bluetooth Terminal' but maybe only for android?
- Python + pySerial script for scripted parameter sweeps (I can't, if some of you can)

Safety Considerations
------------
- Never call blocking printing or acquire mutexes inside ISRs. All ISRs are
  debounced and only set volatile flags. All prints and state resets happen in
  the main thread.
- Use physical limits: `MAX_SPEED` (currently set to 1.2 m/s, based on DR1 theoretical value, change it to really physical speed)

How the System Reports Values
-----------------------------
Telemetry samples are printed periodically by `dual_printf`:

e.g.
```
[DT:0.050s] Tgt:0.45 0.45 | Real:0.42 0.43 | PWM:0.35 0.38
```

- `[DT:0.050s]` : Actual loop period used for PID (`Timer`-measured)
- `Tgt:v1 v2`  : Target speeds in m/s
- `Real:v1 v2` : Encoder-measured speeds in m/s
- `PWM:u1 u2`  : Normalized PWM commands (range -1.0 .. 1.0)

Command Summary (BLE)
---------------------
- `IP:x.x` -> Set inner-loop Kp
- `II:x.x` -> Set inner-loop Ki
- `ID:x.x` -> Set inner-loop Kd (now we only use PI, because I think thats more than enough )
(P, I, D values all apply to both motors now)

- `OP:x.x` -> Outer-loop(line) Kp
- `OV:x.x` -> Outer-loop Ki
- `OD:x.x` -> Outer-loop Kd
- `RV:x.x` -> Race base velocity (m/s)

No need to terminate commands with `\n` or `\r`.

Quick Start - Preparing the Robot
---------------------------------
1. Ensure the motors are securely mounted and wheels free to spin.
2. Place the robot on a stable flat bench. Do not run at full speed yet.
3. Connect USB serial (115200) and BLE terminal (Group11, 9600).
4. Power on and wait for the system to show `=== System IDLE ===`.

Part A — Motor (Inner-Loop) PID Tuning (Speed Control)
-----------------------------------------------------
Goal: make the motor follow a target speed quickly without oscillation.

Parameters now (only based on my short test):
- `Kp = 0.5`
- `Ki = 1.0`
- `Kd = 0.0`

Step 1 — Kp (Proportional) — speed of response
1. Set `Ki = 0` and `Kd = 0` via BLE: `II:0.0`, `ID:0.0`.
2. Increase `IP` gradually: e.g. start `IP:0.2`, then `IP:0.4`, `IP:0.6`.
3. For each value: command a step input (set pot to desired target), observe:
   - Rise time (how fast it approaches target)
   - Overshoot / oscillation
4. If oscillation appears, reduce `Kp`. If sluggish, increase up to safe range.

Step 2 — Ki (Integral) — remove steady-state error
1. With `Kp` selected, slowly increase `Ki` (e.g., 1.0 → 5.0 → 10.0).
2. Watch steady-state error: if robot cannot reach the target, increase `Ki`.
3. If integral wind-up occurs (large overshoot), add anti-windup or lower Ki.

Step 3 — Kd (Derivative) — damping and disturbance rejection
1. Add small `Kd` (e.g., `ID:0.02`) to reduce overshoot and damp oscillation.
2. Increase carefully; derivative amplifies high-frequency noise from encoders.

Anti-windup notes
- Integral is reset on task switching and optionally when crossing line center in RACE.
- If you see integral accumulation during long stalls, use a smaller Ki or
  clamp integral state (code already applies clamping when using PIDController).

Part B — Line Following (Outer-Loop) Tuning (RACE mode)
------------------------------------------------------
Goal: produce a steering correction from line position and keep base velocity
steady. The outer loop outputs `steer_correction` which is added/subtracted to
left/right base speed.

Gains now(outer) (without any testing):
- `Kp_outer = 1.5`
- `Ki_outer = 0.1`
- `Kd_outer = 0.05`

Procedure
1. Place the robot on the track at low base speed (e.g., `RV:0.3`).
2. Use `js_fire` to start race only when ready (RACE mode shows READY menu).
3. Observe `Pos` and `Correction` telemetry in RACE mode.
4. If steering is too weak: increase `Kp_outer`.
5. If oscillatory steering: add `Kd_outer` to damp, or reduce `Kp_outer`.
6. `Ki_outer` can be small; it helps correct slowly varying offset (sensor miscalibration).

Lost-line strategy
- If sensors return near-zero sum, code will reuse `last_line_pos` to avoid
  sudden flips; consider implementing a lost-line timeout to safely stop
  after N consecutive missed samples (recommended > 300ms).

Part C — Race Base Velocity (`race_v_base`) and Start Procedure
---------------------------------------------------------------
1. `race_v_base` sets the nominal forward speed; send e.g. `RV:0.5` via BLE to change.
3. Bind `js_fire` to start the race; ISR sets a flag and main thread clears integrals and prints the start message.

Practical tuning loop for RACE
1. Set `RV:0.4` and test on straight track to validate speed tracking.
2. Tune inner loop first (Part A) until both motors track `race_v_base` precisely.
3. Switch to track mode, tune outer loop (Part B) at low speed.
4. Gradually raise `RV` and verify stability at each increment.

Tips
-------------
- Log to file: use a short Python script to capture serial telemetry and plot
  `Tgt`, `Real`, and `PWM` over time for quantitative tuning.
- Use automated step-test: apply a step target and measure rise time and overshoot.
- If one motor consistently lags, consider separate `Kp/Ki` per motor.
- Consider implementing parameter persistence to flash memory once tuned.

Troubleshooting Common Symptoms
-------------------------------
- Oscillation after increasing Kp: reduce Kp, increase Kd slightly.
- Slow convergence: increase Ki, but watch for overshoot.
- Sudden yaw or drift at start: ensure `last_line_pos` is reset at race start
  (the code does this) and check sensor calibration.
- BLE commands not applied/not connected: BLE module disconnect and reconnect

Appendix: Example BLE session (quick copy/paste)
-----------------------------------------------
```
IP:0.6
II:5.0
ID:0.02
RV:0.5
OP:1.5
```
================================================================================
