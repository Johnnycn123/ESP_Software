# ESP Software - Complete User Guide

## 1. Introduction
This guide describes the software architecture and operation of the ESP (Electronic Systems Project) robot, built on the **ST Nucleo-F401RE** platform using **Mbed OS**. The system implements a robust, modular, and real-time control architecture for a differential drive robot.

---

## 2. Hardware Architecture
- **MCU**: STM32F401RE (ARM Cortex-M4)
- **Motors**: Dual DC motors with quadrature encoders (256 PPR).
- **Line Sensors**: 6-channel IR reflectance sensors for line tracking.
- **Wireless**: HM-10 Bluetooth module (BLE) for remote diagnostics and tuning.
- **Controls**: On-board joystick (FIRE button) and dual potentiometers for manual input.

---

## 3. Software Architecture
The project follows a **Decoupled Architecture** where hardware abstraction is separated from control logic.

### 3.1 Modular Design
- **`Motor` Class**: Encapsulates PWM generation and encoder speed calculation.
- **`PIDController` Class**: Standard PID algorithm with anti-windup and derivative filtering.
- **`BleParser` Class**: Handles incoming Bluetooth commands using a non-blocking character-by-character parser.
- **`lsens` Class**: Interfaces with the 6-channel IR sensor array.

### 3.2 Threading & Timing
The main loop runs as a high-level task scheduler. Time-critical functions (like speed calculation) use the `Timer` class to measure the **actual dt** (elapsed time), ensuring PID accuracy even if the loop frequency varies.

---

### 4. Operational Modes (Tasks)
Press the **FIRE button** on the joystick to cycle through the system states.

### 4.1 IDLE Mode (Default)
- **State**: Motors are stopped, and PID integrals are reset.
- **Purpose**: Safety mode for powering up or standby.
- **Telemetry**: Displays `=== System IDLE ===`.

### 4.2 TASK 1: PID Speed Control
- **Logic**: Implements a "True-DT" PID control loop.
- **Inputs**: 
        - Left Potentiometer sets Motor 1 target speed.
        - Right Potentiometer sets Motor 2 target speed.
- **Scaling**: Target speed is scaled to the physical limit defined as `MAX_SPEED` (1.2 m/s).
- **Telemetry**: Real-time output of Target vs. Actual speed, PWM commands, and measured loop timing (dt).

### 4.3 RACE Mode: Ready → Start → Track
- **Logic**: Two-stage state machine: READY menu (standby) and RUN (line-following tracking).
- **How to start**: Enter `RACE` mode by cycling states (FIRE button). When in `RACE` mode, push the joystick UP (`js_up`) to START.
- **Race flow**:
    1. READY: vehicle is stationary; `race_v_base` can be adjusted and the system waits for `js_up`.
    2. RUN: after `js_up`, the outer loop (line PID) computes a steering correction and inner speed PID tracks target wheel speeds.
- **Telemetry**: RACE mode prints `Pos`, `Correction` (steer output), and wheel speeds. Example:

```
[RUN] Pos:0.12 Correction:0.08 | V(0.50, 0.49) | S6:0.12
```

**Notes**:
- Adjust `race_v_base` via BLE (`RV:x.x`) while in READY mode.
- `last_line_pos` is reset when the race starts to avoid stale direction memory.
- Sensor calibration and detailed tuning steps are in `doc/TUNING_GUIDE.md`.

---

## 5. Bluetooth Tuning & Commands
For full step-by-step tuning procedures and troubleshooting, see `doc/TUNING_GUIDE.md`.

Quick BLE command summary (for quick adjustments):

- `IP:x.x` -> set inner-loop Kp (both motors)
- `II:x.x` -> set inner-loop Ki
- `ID:x.x` -> set inner-loop Kd
- `OP:x.x` -> set outer-loop (line) Kp
- `RV:x.x` -> set race base velocity (m/s)

All BLE commands require a final `\n` or `\r`. Use the BLE terminal app connected to `Group11` at 9600 bps.

---

## 6. Safety & Protection
- **Integrate Reset**: Integral terms are automatically cleared when switching tasks to prevent "jumps".
- **Timing Protection**: If the loop stalls (dt > 100ms), the PID skips the calculation to prevent integral explosion.
- **De-jitter Logic**: Motors are forced to zero if target speed is below 0.05 m/s to prevent low-speed oscillations.

---

## 7. Compilation & Deployment
Use the Mbed CLI to build the project:
```bash
mbed compile -t GCC_ARM -m NUCLEO_F401RE
```
Flash the resulting `.bin` file to the Nucleo board via USB drag-and-drop.
