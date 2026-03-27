/**
 * Motor HAL Refactoring Migration Guide
 * 
 * ============================================================================
 * WHAT CHANGED
 * ============================================================================
 * 
 * OLD Architecture (Tightly Coupled):
 *   Motor::set_speed(float target_mps)  → PI controller runs internally in Ticker
 *   Motor::get_speed()                   → Returns computed speed
 *   Problem: Hidden async control, no unified time-base, internal Ticker breaks real-time
 * 
 * NEW Architecture (Decoupled HAL):
 *   Motor::update_speed(float dt)        → External loop calls this at fixed frequency
 *   Motor::get_speed_mps()               → Returns current speed (sign preserved)
 *   Motor::set_pwm_command(float u)      → Direct PWM [-1.0, 1.0] command
 *   Benefit: Full control over timing, state-based, bidirectional support
 * 
 * ============================================================================
 * HOW TO MIGRATE TASK1 (PI Speed Control)
 * ============================================================================
 * 
 * Step 1: Move PI controller from Motor class to main.cpp
 * 
 * Step 2: Call update_speed() at 50ms intervals (already inside 50ms loop):
 *   ```cpp
 *   motor1.update_speed(0.050f);  // dt = 50ms
 *   motor2.update_speed(0.050f);
 *   ```
 * 
 * Step 3: Replace motor.set_speed(target_mps) with PI control loop:
 *   ```cpp
 *   // PI controller variables (keep in main.cpp, not in Motor)
 *   static float m1_integral_error = 0.0f;
 *   static float m1_Kp = 0.5f, m1_Ki = 5.0f;
 *   
 *   // Compute PI output
 *   float m1_actual = motor1.get_speed_mps();
 *   float m1_error = target_m1 - m1_actual;
 *   m1_integral_error += m1_error * 0.050f;
 *   
 *   // Anti-windup
 *   if (m1_integral_error > (1.0f / m1_Ki)) m1_integral_error = 1.0f / m1_Ki;
 *   if (m1_integral_error < -(1.0f / m1_Ki)) m1_integral_error = -(1.0f / m1_Ki);
 *   
 *   // PWM command (output clamped to [-1.0, 1.0])
 *   float u_m1 = m1_Kp * m1_error + m1_Ki * m1_integral_error;
 *   motor1.set_pwm_command(u_m1);
 *   ```
 * 
 * Step 4: Optionally refactor into a separate PI_Controller class for cleanliness
 * 
 * ============================================================================
 * BENEFITS OF NEW ARCHITECTURE
 * ============================================================================
 * 
 * ✓ Real-time Determinism: No hidden Ticker interference
 * ✓ Unified Time-Base: All control loops at 50ms, single scheduler
 * ✓ Bidirectional: Speed preserves sign for reverse motion & differential steering
 * ✓ Modularity: Easy to swap PI/PD/MPC controllers
 * ✓ Testing: Motor becomes stateless and easily mockable
 * ✓ Scalability: Prepares for multi-loop cascade control (line-following + speed)
 * 
 * ============================================================================
 * CURRENT TEMPORARY SOLUTION (Quick Fix)
 * ============================================================================
 * 
 * For now, simplify TASK1 to use potentiometer directly as PWM command
 * (no PI control inside loop - we'll add proper control later):
 * 
 *   ```cpp
 *   case TASK1: {
 *     if (!printed) {
 *       dual_printf("\r\n\nTask 1: PWM Demo (Direct Potentiometer)\n");
 *       printed = true;
 *     }
 *     
 *     // Read potentiometers [-1.0, 1.0]
 *     float rpm_m1 = (potL.read() * 2.0f) - 1.0f;  // Remap to [-1, 1]
 *     if (rpm_m1 > 1.0f) rpm_m1 = 1.0f;
 *     if (rpm_m1 < -1.0f) rpm_m1 = -1.0f;
 *     
 *     float rpm_m2 = (potR.read() * 2.0f) - 1.0f;
 *     if (rpm_m2 > 1.0f) rpm_m2 = 1.0f;
 *     if (rpm_m2 < -1.0f) rpm_m2 = -1.0f;
 *     
 *     // Update encoder readings
 *     motor1.update_speed(0.050f);
 *     motor2.update_speed(0.050f);
 *     
 *     // Set PWM commands directly
 *     motor1.set_pwm_command(rpm_m1);
 *     motor2.set_pwm_command(rpm_m2);
 *     
 *     // Get and print current speeds
 *     float real_m1 = motor1.get_speed_mps();
 *     float real_m2 = motor2.get_speed_mps();
 *     
 *     static int print_counter = 0;
 *     if (++print_counter >= 10) {
 *       print_counter = 0;
 *       dual_printf("\rCmd(L:%.2f R:%.2f) | Speed(M1:%.2f M2:%.2f)   ",
 *              rpm_m1, rpm_m2, real_m1, real_m2);
 *     }
 *     
 *     ThisThread::sleep_for(50ms);
 *   }
 *   break;
 *   ```
 * 
 * ============================================================================
 */
