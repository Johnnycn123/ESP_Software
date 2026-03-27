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

## 4. Operational Modes (Tasks)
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

### 4.3 TASK 3: Sensor Calibration
- **Logic**: Reads raw values from all 6 line sensors simultaneously.
- **Purpose**: Used for manual calibration and testing of sensor thresholds.

---

## 5. Bluetooth Remote Tuning Guide
The system supports real-time tuning of control parameters without needing to recompile or restart the robot.

### 5.1 Connection Settings
- **Bluetooth Name**: `Group11`
- **Baud Rate**: 9600 bps
- **Format**: Text commands ending with `\n` or `\r`.

### 5.2 Tuning Commands (Case-Insensitive)
The parser uses a 2-character prefix to route commands:

| Command | Function | Range |
|---------|----------|-------|
| `IP:[val]` | Set **Inner Loop Kp** (Proportional) | 0.0 - 50.0 |
| `II:[val]` | Set **Inner Loop Ki** (Integral) | 0.0 - 50.0 |
| `ID:[val]` | Set **Inner Loop Kd** (Derivative) | 0.0 - 50.0 |
| `OP:[val]` | Set **Outer Loop Kp** (Reserved) | - |

**Example**: Sending `IP:0.85` will update both motor controllers to use a Proportional gain of 0.85.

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
