# ESP Software - Complete User Guide

## 1. Introduction

This guide describes the current software behavior of the ESP robot on **NUCLEO-F401RE** with **Mbed OS**.

The codebase uses a decoupled control layout:
- HAL components (`Motor`, `lsens`) handle hardware I/O
- control logic (`PIDController`, `LineFollower`) runs in `main.cpp`
- BLE command parsing updates runtime parameters without recompilation

---

## 2. Hardware Overview

- MCU: STM32F401RE (Cortex-M4)
- Actuation: dual DC motors with quadrature encoders
- Sensing: 6-channel IR reflectance array (S1..S6)
- Wireless: HM-10 BLE module (`Group11`, 9600 bps)
- Local input: joystick center button (`JS_FIRE`) and dual potentiometers

---

## 3. Runtime Architecture

### 3.1 Main-loop scheduling
- a single periodic loop (nominal 50 ms)
- measured `dt` from `Timer` is passed into speed and PID updates
- control remains stable even if print/load jitter slightly changes loop duration

### 3.2 Main components
- `Motor`: encoder delta -> signed speed (`m/s`), and normalized PWM command (`-1..1`)
- `PIDController`: configurable PID with anti-windup and derivative limiting
- `LineFollower`: line state machine and steering generation from sensor confidence
- `BleParser`: non-blocking command parser for tuning and race triggers

---

## 4. Operating Modes

Press `JS_FIRE` to cycle:
`IDLE -> TASK1 -> TASK2 -> RACE READY -> RACE RUN -> IDLE`

### 4.1 IDLE
- motors forced to zero
- safe standby mode
- telemetry shows `=== System IDLE ===`

### 4.2 TASK1 - True-dt speed control test
- left/right pots set target speed for motor1/motor2
- targets are scaled by `MAX_SPEED` (1.2 m/s)
- inner PID tracks speed and prints:
  - measured `dt`
  - target speed
  - actual speed
  - PWM command

### 4.3 TASK2 - Sensor monitor
- reads calibrated + filtered S1..S6 values
- keeps motors stopped
- prints normalized sensor values for calibration checks

### 4.4 RACE mode

#### READY
- motors stopped
- waits for start command
- start triggers:
  - joystick `JS_FIRE`, or
  - BLE `GO`
- `RV:x.x` can change base speed before/during run

#### RUN
- `LineFollower` computes steering from front sensor confidence (current control uses S2/S3/S4)
- S6 is used as look-ahead/recovery signal
- inner speed PID tracks:
  - `target_v1 = race_v_base + steer`
  - `target_v2 = race_v_base - steer`

#### TURN sub-flow (BLE `TURN`)
- pre-hold: short freeze
- in-place turn: encoder-count based differential rotation
- settle hold: stop briefly, then resume line following

---

## 5. BLE Commands

### 5.1 Motion/state commands
- `GO` -> start race in `RACE READY`
- `TURN` -> trigger 180-degree turnaround flow in `RACE RUN`
- `N` -> request next task/state

### 5.2 Parameter commands
- inner loop: `IP:x.x`, `II:x.x`, `ID:x.x`
- outer loop: `OP:x.x`, `OI:x.x`, `OD:x.x`
- race base speed: `RV:x.x` (internally clamped to `<= 1.2`)

Notes:
- parser executes buffered command on newline/carriage-return
- numeric values outside expected range are rejected

---

## 6. Current default parameters (from code)

- Inner PID (`m1_pid`, `m2_pid`):
  - `Kp=0.5`, `Ki=1.0`, `Kd=0.0`
- Outer PID runtime-tuned in `main.cpp`:
  - `Kp=1.55`, `Ki=0.02`, `Kd=0.12`
  - derivative limit `3.0`, integral limit `1.0`, anti-windup enabled
- `race_v_base = 0.5` m/s
- `MAX_SPEED = 1.2` m/s

---

## 7. Safety mechanisms

- dt guard: invalid/large dt falls back to nominal value
- integral reset on mode switches and key phase transitions
- low-target de-jitter in TASK1 (`target < 0.05` -> force zero + reset)
- non-blocking BLE writes in `dual_printf` to protect control loop timing

---

## 8. Build and flash

```bash
mbed compile -m NUCLEO_F401RE -t GCC_ARM
```

Generated firmware is under `BUILD/NUCLEO_F401RE/GCC_ARM/`.
Copy the `.bin` to the board USB mass-storage drive, then press reset.
