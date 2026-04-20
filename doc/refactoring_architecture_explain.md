================================================================================
MOTOR CLASS REFACTORING COMPLETE - ARCHITECTURE SUMMARY
================================================================================

> Status note (2026-04): this document describes the refactor rationale and is
> kept for design history. For current runtime behavior and commands, prioritize
> `doc/USER_GUIDE.md` and `doc/TUNING_GUIDE.md`.
>
> Addendum: BLE `TURN` sequencing lives in `Turn180Controller` (`include/turn_180.hpp`,
> `src/turn_180.cpp`), not in `Motor`. `Motor` remains a signed-PWM HAL; inner speed
> PIDs use output range **[-1, 1]** for reverse/brake where needed.

# Before vs After

## BEFORE (Tightly Coupled, Control Inside Motor)
```
Main Loop (50ms)
    ├─ Read Potentiometer
    ├─ Call motor1.set_speed(target_mps)  
    │   └─ [Inside Motor] Ticker callback (20ms) runs PI control
    │       ├─ Reads encoder (independent timing!)
    │       ├─ Runs PI algorithm
    │       └─ Updates PWM
    └─ Call motor1.get_speed()  → Returns last computed speed

Problems:
  ✗ Hidden Ticker breaks global time synchronization
  ✗ Main loop can't control motor update frequency
  ✗ Speed always absolute value (no reverse/differential steering)
  ✗ PI controller parameters hardcoded in Motor class
  ✗ Tight coupling: Motor owns control policy
```

## AFTER (Decoupled HAL, Control Outside Motor)
```
Main Loop (50ms) - Single unified scheduler
    ├─ [Update Phase]
    │   ├─ motor1.update_speed(0.050f)  → Reads encoder, computes dv/dt
    │   └─ motor2.update_speed(0.050f)
    │
    ├─ [Control Phase] - PI controller here
    │   ├─ error = target - motor1.get_speed_mps()
    │   ├─ u = Kp*error + Ki*integral_error  [Your algorithm]
    │   └─ motor1.set_pwm_command(u)  → Direct PWM output
    │
    └─ ... (Repeat with motor2, outer control loops, etc.)

Benefits:
  ✓ Unified time-base: All updates at 50ms, predictable
  ✓ State externalization: Control loops in main.cpp are visible & modifiable
  ✓ Speed preserves sign: Supports bidirectional & differential control
  ✓ Composable: Input → Motor → Output (pure HAL)
  ✓ Mockable: Easy to test control algorithms independently
  ✓ Scalable: Ready for cascade control (outer PID loop + inner PI loop)
  ✓ Flexibility: Swap PI adaptive controllers without touching Motor
```

================================================================================
# Key Interface Changes

| Aspect | OLD | NEW |
|--------|-----|-----|
| **Speed Update** | Hidden Ticker (20ms) | `update_speed(float dt)` called externally |
| **Set Command** | `set_speed(float target_mps)` with PI inside | `set_pwm_command(float u)` [-1.0, 1.0] |
| **Read Speed** | `get_speed()` returns abs value | `get_speed_mps()` with sign preserved |
| **Control Policy** | Hardcoded PI (Kp, Ki) | User provides control loop in main.cpp |
| **Timing** | Motor controls update frequency | External loop controls via dt parameter |

================================================================================
# API Breakdown

## Motor Constructor
```cpp
Motor motor1(M1_DIROUT, BIPOLAR1, M1_PWMOUT, MTR_PRD_US, 
             M1_CHB, M1_CHA,      // encoder channels
             M1_FWD, M1_BACK);    // [NEW] direction constants
```

## Sense (Read Encoder)
```cpp
// Call every control cycle (50ms rightnow, change if needed!!!)
motor1.update_speed(0.050f);       // dt in seconds

// Get current speed [m/s] with sign
float v = motor1.get_speed_mps();  // Positive = forward, Negative = backward
```

## Act (Drive Motor)
```cpp
// Normalized PWM command [-1.0, 1.0]
// Automatically:
//   - Maps sign to direction (forward/backward)
//   - Applies hardware inversion (PWM is inverted logic)
motor1.set_pwm_command(u);         // u ∈ [-1.0, 1.0]
```

## Basic Direction Control
```cpp
motor1.set_dir(M1_FWD);            // Set forward direction
int dir = motor1.get_dir();        // Read direction pin state
motor1.toggle_dir();               // Toggle direction
```

================================================================================
# Typical Usage Pattern (for 50ms Control Loop)

```cpp
const float DT = 0.050f;  // 50ms control cycle

while(1) {
  // ===== SENSE PHASE =====
  motor1.update_speed(DT);
  motor2.update_speed(DT);
  
  // ===== CONTROL PHASE =====
  
  // Example 1: Simple proportional control
  float v1 = motor1.get_speed_mps();
  float u1 = Kp * (target_speed - v1);
  motor1.set_pwm_command(u1);
  
  // Example 2: PI control with anti-windup
  static float integral1 = 0;
  float error1 = target - motor1.get_speed_mps();
  integral1 += error1 * DT;
  integral1 = clamp(integral1, -1/Ki, 1/Ki);  // Anti-windup
  float u1 = Kp*error1 + Ki*integral1;
  motor1.set_pwm_command(clamp(u1, -1, 1));
  
  // Example 3: Differential steering (outer loop)
  float line_error = compute_line_error(sensor_data);
  float speed_diff = Kd * line_error;  // Outer PD loop
  float target_m1 = base_speed - speed_diff;
  float target_m2 = base_speed + speed_diff;
  // Then apply inner PI loops for m1, m2... (cascade control)
  
  ThisThread::sleep_for(50ms);
}
```

================================================================================
# Architectural Pattern: Sense-Plan-Act (SPA)

This refactoring enables proper SPA separation:

```
SENSE (50ms)
  ├─ motor1.update_speed(0.050f)
  ├─ lsensor.read_all()
  └─ Handle incoming BLE commands

PLAN (50ms)
  ├─ Compute errors (speed, line deviation, heading)
  ├─ Execute control laws (PI speed, PD line-following)
  └─ Compute motor commands

ACT (50ms)
  ├─ motor1.set_pwm_command(u1)
  └─ motor2.set_pwm_command(u2)
```

All synchronized to global 50ms tick → deterministic real-time behavior

================================================================================
# Next Steps for PI Speed Control Implementation

When you're ready to add PI control back (outside Motor):

```cpp
// Define PI controller for each motor (in main.cpp)
struct MotorController {
    float target_speed;
    float Kp, Ki;
    float integral_error;
    
    float compute(float actual_speed, float dt) {
        float error = target_speed - actual_speed;
        integral_error += error * dt;
        integral_error = clamp(integral_error, -1/Ki, 1/Ki);
        return Kp * error + Ki * integral_error;
    }
};

MotorController m1_ctrl, m2_ctrl;

// In main loop:
motor1.update_speed(DT);
float u1 = m1_ctrl.compute(motor1.get_speed_mps(), DT);
motor1.set_pwm_command(u1);
```

================================================================================
# Removed Components

Deleted from Motor class:
  ✗ Ticker pulse_sampler (was 20ms hidden timer)
  ✗ target_speed (was set by app, didn't match dt)
  ✗ integral_error (PI state)
  ✗ Kp, Ki (hardcoded gains)
  ✗ calc_speed() (now update_speed with explicit dt)
  ✗ set_speed() (replaced with set_pwm_command())
  ✗ Motors_low, turn_clkw, etc. macros (test cruft)

Kept in Motor class:
  ✓ Encoder reading (HAL responsibility)
  ✓ PWM driving (HAL responsibility)
  ✓ Direction control (basic GPIO)

================================================================================
# Thread Safety (For Future Multi-threaded Extensions)

Current implementation assumes single-threaded 50ms control loop.

If later you add threads (e.g., BLE handling thread):
  - Motor.get_speed_mps() is read-only → safe
  - Motor.set_pwm_command() and update_speed() are write → should be synchronized
  - Consider: Mutex or atomic<> wrappers if needed

================================================================================
