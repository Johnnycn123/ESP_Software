================================================================================
Bluetooth PID Tuning Feature - User Guide
================================================================================

# Feature Overview

TASK1 now integrates PI speed control and real-time Bluetooth parameter tuning:

✓ Set target speed via potentiometer (0 ～ 1.2 m/s)
✓ PI controller calculates motor PWM command
✓ Adjust Kp, Ki, Kd parameters in real-time via Bluetooth (using modular BleParser)
✓ USB and Bluetooth output telemetry data synchronously

================================================================================
# Tuning Command Format

## Send Commands (case-insensitive)
The system uses a 2-character prefix for command routing:
- `IP:0.8\n`   → Set Inner Loop Kp = 0.8
- `II:5.0\n`   → Set Inner Loop Ki = 5.0  
- `ID:0.05\n`  → Set Inner Loop Kd = 0.05
- `OP:0.5\n`   → Reserved for Outer Loop tuning (Reserved for line tracking)

Note: **Must end with carriage return `\n` or line feed `\r`**

## Tools
- **Mobile App:** Any Bluetooth app capable of sending text (e.g., Bluetooth Terminal)
- **Windows:** Serial Assistant / putty / cutecom
- **Linux/Mac:** minicom or Python pySerial

## Example
```
>>> [Send] IP:0.6\n
<<< [Feedback] [BLE] INNER Kp Update: 0.60

>>> [Send] II:4.5\n  
<<< [Feedback] [BLE] INNER Ki Update: 4.50

>>> [Send] ID:0.02\n
<<< [Feedback] [BLE] INNER Kd Update: 0.02
```

================================================================================
# Real-time Telemetry Output

Output every 500ms (sampling every 10×50ms cycles):

```
[DT:0.050s] Tgt:0.45 0.45 | Real:0.42 0.43 | PWM:0.35 0.38
```

Field Explanation:
- **[DT:0.050s]**            - Actual loop timing measured by hardware timer
- **Tgt:v1 v2**              - Target speed [m/s]
- **Real:v1 v2**             - Actual speed [m/s] (measured via encoders)
- **PWM:u1 u2**              - Motor PWM command [-1.0, 1.0]

================================================================================
# Usage Steps

1. **Power On**
   - Connect device to serial/Bluetooth
   - Wait for initialization to complete (approximately 1 second)

2. **Switch to TASK1**
   - Press the button on the robot (FIRE button)
   - Serial output: `Task 1: True-DT PID Speed Control`

3. **Set Target Speed**
   - Turn left potentiometer → Motor 1 target speed
   - Turn right potentiometer → Motor 2 target speed
   - Observe actual speed output on USB/Bluetooth

4. **Adjust PID Parameters**
   - Open Bluetooth Terminal app (connected to "Group11")
   - Send `IP:0.6` → Kp updates immediately
   - Observe motor response (faster acceleration/better stability)
   - Fine-tune iteratively until satisfied

5. **View Automatic Feedback**
   - After each parameter adjustment, console outputs:
     ```
     [BLE] INNER Kp Update: 0.60
     ```
   - Telemetry data automatically displays speed error and current PWM duty.

================================================================================
# Typical Tuning Workflow

## Initial Configuration (Factory Settings)
- Kp = 0.6  (Proportional gain, controls response speed)
- Ki = 5.0  (Integral gain, eliminates steady-state error)
- Kd = 0.0  (Derivative gain, currently unused)

## Tuning Recommendations

### Step 1: Adjust Kp (Response Speed)
```
Set potentiometer target to 1.0 m/s
Observe acceleration behavior:
- Too small (Kp < 0.3)     → Response too slow, speed rises gradually
- Ideal (Kp ≈ 0.6)         → Fast response without oscillation   
- Too large (Kp > 1.0)     → Oscillation or overshoot

Send: P:0.6
```

### Step 2: Adjust Ki (Steady-State Error)
```
Fix potentiometer at 2.0 m/s target
Observe final stable speed:
- Ki too small     → Cannot reach target speed
- Ki ideal         → Speed converges to target quickly   
- Ki too large     → Integral saturation, severe overshoot

Send: I:5.0
```

### Step 3: Fine-tune Kd (Disturbance Rejection)
```
Manually disturb motor (e.g., gently press wheel)
Observe recovery time:
- Kd ≈ 0    → Slow recovery after disturbance
- Kd increased   → Faster recovery (but prone to oscillation)

Send: D:0.02
```

================================================================================
# Code Architecture

## Core PI Control Flow
```cpp
// 1. Sense
motor1.update_speed(DT);  // Read speed from encoder

// 2. Plan
float u1 = m1_pid.update(target_v1, actual_v1, DT);
        ↓
        Kp * (target - actual)      [P term]
      + Ki * ∫(target - actual)dt  [I term]
      + Kd * d(error)/dt           [D term]

// 3. Act
motor1.set_pwm_command(u1);  // [-1.0, 1.0]
```

## Bluetooth Tuning Parser (handle_ble_tuning)
```
while(1):
    If Bluetooth has data:
        Read character → Buffer → Wait for '\n' or '\r'
        Parse command (first character: P/I/D)
        Call m1_pid.set_kp/set_ki/set_kd
        Clear buffer → Wait for next command
```

## Print Performance
- USB (115200 bps): Complete transmission within 50ms
- Bluetooth (9600 bps): May buffer partially, uses writable() check

================================================================================
# Troubleshooting

| Problem | Cause | Solution |
|---------|------|----------|
| Bluetooth parameter feedback not received | Baud rate mismatch | Ensure BT_RX/TX baud rate is 9600 |
| Parameter update not taking effect | Missing line terminator | Ensure sending `P:0.8\n` not `P:0.8` |
| Motor not moving | PI control issue | Check if target speed > 0, verify potentiometer |
| Speed oscillates severely | Kp too large | Gradually reduce Kp (e.g., 0.6 → 0.4) |
| Speed cannot reach target | Ki too small | Gradually increase Ki (e.g., 5.0 → 7.0) |

================================================================================
# Advanced Features (Future Extensions)

1. **Dynamic Kp Adjustment** - Auto-select gain based on load
2. **Parameter Persistence** - Store optimal PID parameters to Flash
3. **Offline Auto-tuning** - Automatically scan optimal parameters
4. **Independent Motor Control** - Different Kp/Ki for Motor1 and Motor2

================================================================================
