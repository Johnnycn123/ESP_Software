#include "mbed.h"
#include "motor.hpp"
#include "pins.hpp"
#include "lsens.hpp"
#include "pid_controller.hpp"
#include "line_follower.hpp"
#include "ble_parser.hpp"
/* #include "printy.hpp"
#include "C12832.h" */
#include <cmath>
#include <string.h>
#include <stdlib.h>
#include <cstdarg>
#include <rtos.h>
#include <chrono>

using namespace std::chrono;

#define SLEEP(x) (ThisThread::sleep_for(std::chrono::milliseconds(x)))

volatile enum {
  IDLE, TASK1, TASK2, RACE
} task;

// Hardware object definitions
DigitalOut mdb_enable(MDB_ENABLE);
AnalogIn potL(POT_LIN); 
AnalogIn potR(POT_RIN);

InterruptIn jsfire(JS_FIRE);

// Set the motor PWM period to 50us (= 20 kHz)
const int MTR_PRD_US = 50;

Motor motor1(M1_DIROUT, BIPOLAR1, M1_PWMOUT, MTR_PRD_US, M1_CHB, M1_CHA, M1_FWD, M1_BACK);
Motor motor2(M2_DIROUT, BIPOLAR2, M2_PWMOUT, MTR_PRD_US, M2_CHB, M2_CHA, M2_FWD, M2_BACK);

BufferedSerial pc(USBTX, USBRX, 115200);
BufferedSerial bt(BT_TX, BT_RX, 9600);
DigitalOut status_led(BT_STATUS_LED); 

// Line Sensor Instantiation
lsens lsensor(LS1, LS2, LS3, LS4, LS5, LS6, SENS_EN[0], SENS_EN[1], SENS_EN[2]);

// Global Variables
volatile bool printed = false;
volatile bool race_running = false; // Is race in progress?
volatile bool race_go_req = false;  // BLE "GO" request flag
volatile bool race_turn_req = false; // BLE "TURN" request flag
float race_v_base = 0.5f;           // Default race starting speed (0.5 m/s)
const float MAX_SPEED = 1.2f;       // Maximum real speed limit

// PID instances declaration with initial gains
PIDController m1_pid(0.5f, 1.0f, 0.0f, 0.0f, 1.0f); //kp, ki, kd, out_min, out_max
PIDController m2_pid(0.5f, 1.0f, 0.0f, 0.0f, 1.0f);
PIDController line_pid(1.5f, 0.1f, 0.05f, -0.8f, 0.8f); // Outer PID

// --- ISR Communication & Debounce Flags ---
volatile bool task_switch_req = false;
volatile uint64_t last_fire_time = 0;

// Instantiate the Bluetooth command parser with dependency injection
BleParser ble_parser(bt, m1_pid, m2_pid, line_pid, race_v_base, race_go_req, race_turn_req, task_switch_req);

// --- Race Global State ---
LineFollowerConfig line_cfg;
LineFollower line_follower(line_pid, line_cfg);

// Mutex to protect serial write operations
static Mutex serial_mutex;

/**
 * Safe dual-serial print function
 * - Uses vsnprintf to prevent buffer overflows
 * - Uses Mutex to ensure thread safety
 * - Uses non-blocking writes for the BLE serial to prevent blocking the control thread
 */
void dual_printf(const char* format, ...) {
    char buffer[256];
    va_list args;
    
    // Format the string (with length checking)
    va_start(args, format);
    vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);
    
    size_t len = strlen(buffer);
    
    // Critical section: Serial access protected by mutex
    serial_mutex.lock();
    
    // USB Serial: Synchronous write (Baud rate is fast enough, won't block)
    pc.write(buffer, len);
    
    // BLE Serial: Non-blocking write 
    // Only write if the buffer has space to avoid blocking the main thread
    if (bt.writable()) {
        bt.write(buffer, len);
    }
    // If the buffer is full, the message is silently dropped to preserve control loop real-time performance
    
    serial_mutex.unlock();
} 

void setup_bluetooth_name() {
    bt.write("AT+NAMEGroup11", 14);
    ThisThread::sleep_for(500ms);
}

// Task Switching Interrupt (Minimalist & Debounced)
void isr_toggle_state(void) {
    // Use modern C++ chrono to get millisecond timestamp from epoch
    uint64_t now = duration_cast<milliseconds>(rtos::Kernel::Clock::now().time_since_epoch()).count();
    
    if (now - last_fire_time > 150) { // 150ms software debounce
        task_switch_req = true;
        last_fire_time = now;
    }
}

void toggle_dir(void) {
  motor1.toggle_dir();
  motor2.toggle_dir();
  return;
}

int main() {
  ThisThread::sleep_for(200ms);

  // S1 + S5 disabled in line-following pipeline; only S2,S3,S4 are used.
  line_cfg.valid_front[0] = false;
  line_cfg.valid_front[1] = true;
  line_cfg.valid_front[2] = true;
  line_cfg.valid_front[3] = true;
  line_cfg.valid_front[4] = false;
  line_cfg.front_weights[0] = 0.0f;
  line_cfg.front_weights[1] = -1.0f;
  line_cfg.front_weights[2] = 0.0f;
  line_cfg.front_weights[3] = 1.0f;
  line_cfg.front_weights[4] = 0.0f;
  line_cfg.track_threshold = 0.16f;
  line_cfg.pre_lost_threshold = 0.06f;
  line_cfg.look_ahead_trigger = 0.60f;
  line_cfg.center_deadband = 0.028f;
  line_cfg.pre_lost_steer_scale = 0.85f;
  line_cfg.recover_steer = 0.32f;      // conservative lost recovery (avoid circling)
  line_cfg.recovering_steer = 0.28f;   // secondary steer after look-ahead reacquire
  line_cfg.lost_hold_time_s = 0.40f;   // hold straight longer before sweep search
  line_follower.set_config(line_cfg);

  task = IDLE;
  mdb_enable = 1; 
  status_led = 0;
  motor1.set_dir(M1_FWD);
  motor2.set_dir(M2_FWD);
  // Use the HAL interface to ensure that the motor is at a standstill at power-up
  motor1.set_pwm_command(0.0f); 
  motor2.set_pwm_command(0.0f);
  lsensor.enable(0);
  lsensor.set_lpf_alpha(0.32f); // faster response with acceptable smoothing
  // Sensor black/white calibration table (example values, should be fine-tuned on real track).
  lsensor.set_calibration(0, 0.93f, 0.06f); // S1 (ignored in weighted error due to failure)
  lsensor.set_calibration(1, 0.93f, 0.06f); // S2
  lsensor.set_calibration(2, 0.93f, 0.06f); // S3
  lsensor.set_calibration(3, 0.93f, 0.06f); // S4
  lsensor.set_calibration(4, 0.93f, 0.06f); // S5
  lsensor.set_calibration(5, 0.93f, 0.06f); // S6 look-ahead trigger
  line_pid.set_kp(1.55f);
  line_pid.set_ki(0.02f);
  line_pid.set_kd(0.12f);
  line_pid.set_derivative_limit(3.0f);
  line_pid.set_integral_limit(1.0f);
  line_pid.set_anti_windup(true);

  // Bluetooth configuration
  bt.set_blocking(false);
  setup_bluetooth_name();

  // Set up interrupts
  jsfire.rise(&isr_toggle_state);
  
  // Declare and start Timer outside the main loop
  static Timer loop_timer;
  loop_timer.start();

  // Turnaround task state (encoder-based 180 turn + settle hold)
  bool turn_active = false;
  bool turn_pre_hold = false;
  bool turn_settling = false;
  int turn_start_p1 = 0;
  int turn_start_p2 = 0;
  static constexpr int TURN_TARGET_PULSE = (ENCODER_PPR * 43) / 20; // ~2.15x PPR, add a bit more turn from ~170deg
  static constexpr float TURN_PWM_CMD = 0.24f; // slightly faster turn
  static constexpr float TURN_TIMEOUT_S = 4.0f; // Safety timeout while turning
  static constexpr float TURN_PRE_HOLD_TIME_S = 1.2f; // freeze before turn starts
  static constexpr float TURN_SETTLE_TIME_S = 1.5f; // hold still before re-entering tracking
  float turn_elapsed_s = 0.0f;
  float turn_pre_hold_elapsed_s = 0.0f;
  float turn_settle_elapsed_s = 0.0f;

  while(1) {
    auto start_race = [&]() {
        race_running = true;
        line_follower.reset();
        lsensor.reset_filter();
        line_pid.reset();     // Clear integral at launch to prevent residual error
        dual_printf("\r\n\n[>>> RACE STARTED <<<] Target Speed: %.2f m/s\n", race_v_base);
        printed = true;       // Prevent printing the READY menu immediately
    };

    // 1. Handle Interrupt Requests (Execute in safe context)
    if (task_switch_req) {
        task_switch_req = false; // Clear flag
        printed = false;
        
        // Single Button State Machine logic
        if (task == IDLE) {
            // State 1: IDLE -> TASK 1 (Speed tuning)
            m1_pid.reset(); m2_pid.reset();
            task = TASK1;
        } 
        else if (task == TASK1) {
            // State 2: TASK 1 -> TASK 2 (Sensor monitor)
            task = TASK2;
        }
        else if (task == TASK2) {
            // State 2: TASK 1 -> RACE READY (Prepare for start)
            m1_pid.reset(); m2_pid.reset(); line_pid.reset();
            race_running = false;
            turn_active = false;
            turn_pre_hold = false;
            turn_settling = false;
            race_turn_req = false;
            line_follower.reset();
            task = RACE;
        } 
        else if (task == RACE && !race_running) {
            // State 3: RACE READY -> RACE RUN (Full speed start!)
            start_race();
        } 
        else if (task == RACE && race_running) {
            // State 4: RACE RUN -> IDLE (Emergency stop, return to start)
            m1_pid.reset(); m2_pid.reset(); line_pid.reset();
            race_running = false;
            turn_active = false;
            turn_pre_hold = false;
            turn_settling = false;
            race_turn_req = false;
            line_follower.reset();
            task = IDLE;
        }
    }

    // 2. Call Bluetooth command parser
    ble_parser.process();

    // 3. BLE GO can also trigger race start in READY state
    if (race_go_req) {
        if (task == RACE && !race_running) {
            race_go_req = false;
            start_race();
        }
    }

    switch (task) {
      case IDLE:
        if (!printed) {
          dual_printf("\r\n\n=== System IDLE ===\n");
          printed = true;
        }
        
        motor1.set_pwm_command(0.0f);
        motor2.set_pwm_command(0.0f);
        
        ThisThread::sleep_for(50ms);
      break;

      case TASK1: {
        if (!printed) {
          dual_printf("\r\n\nTask 1: True-DT PID Speed Control\n");
          printed = true;
        }
        
        // Calculate the real dt for this round (including printing and execution time)
        float actual_dt = std::chrono::duration<float>(loop_timer.elapsed_time()).count();
        loop_timer.reset(); 
        
        // Protection: If entering the loop for the first time or stuttering for too long, force to ideal value to prevent integral explosion
        if (actual_dt > 0.1f || actual_dt <= 0.0f) {
            actual_dt = 0.05f; 
        }
        
        // 1. SENSE: Pass in the real dt to calculate speed
        motor1.update_speed(actual_dt);
        motor2.update_speed(actual_dt);
        
        // 2. PLAN: Handle input targets
        float pot_left = potL.read() * 2.0f;
        if (pot_left > 1.0f) pot_left = 1.0f; 
        float pot_right = potR.read();
        
        float target_v1 = pot_left * MAX_SPEED;
        float target_v2 = pot_right * MAX_SPEED;
        
        // 3. RUN PID: Pass in the real dt
        float u1 = m1_pid.update(target_v1, motor1.get_speed_mps(), actual_dt);
        float u2 = m2_pid.update(target_v2, motor2.get_speed_mps(), actual_dt);
        
        // Stop de-jitter logic
        if (target_v1 < 0.05f) { u1 = 0.0f; m1_pid.reset(); }
        if (target_v2 < 0.05f) { u2 = 0.0f; m2_pid.reset(); }
        
        // 4. ACT
        motor1.set_pwm_command(u1);
        motor2.set_pwm_command(u2);

        // 5. TELEMETRY
        static int p_cnt = 0;
        if (++p_cnt >= 10) {
            p_cnt = 0;
            dual_printf("\r[DT:%.3fs] Tgt:%.2f %.2f | Real:%.2f %.2f | PWM:%.2f %.2f   ", 
                   actual_dt, target_v1, target_v2, motor1.get_speed_mps(), motor2.get_speed_mps(), u1, u2);
        }

        ThisThread::sleep_for(50ms);
      }
      break;

      case TASK2: {
        if (!printed) {
          dual_printf("\r\n\nTask 2: Sensor Monitor (S1~S6)\n");
          printed = true;
        }

        float sens_read[6] = {0};
        lsensor.read_processed_all(sens_read, 0);

        static int p_cnt = 0;
        if (++p_cnt >= 5) { // Print every ~250ms
            p_cnt = 0;
            dual_printf("\rNorm S1:%.3f S2:%.3f S3:%.3f S4:%.3f S5:%.3f S6:%.3f   ",
                        sens_read[0], sens_read[1], sens_read[2],
                        sens_read[3], sens_read[4], sens_read[5]);
        }

        motor1.set_pwm_command(0.0f);
        motor2.set_pwm_command(0.0f);
        ThisThread::sleep_for(50ms);
      }
      break;

      case RACE: {
        if (!printed) {
          dual_printf("\r\n\n=== RACE MODE: READY ===\n");
          dual_printf("Speed: %.2f m/s | Send 'RV:x.x' via BLE to change.\n", race_v_base);
          dual_printf("Front sensors in control: S2,S3,S4 (S1,S5 disabled) | S6 look-ahead only.\n");
          dual_printf("Push JS_FIRE (Center) or send 'GO' via BLE to START.\n");
          dual_printf("During RUN, send 'TURN' via BLE for encoder-based 180 deg turnaround.\n");
          printed = true;
        }
        
        float actual_dt = std::chrono::duration<float>(loop_timer.elapsed_time()).count();
        loop_timer.reset(); 
        
        // Safety protection
        if (actual_dt > 0.1f || actual_dt <= 0.0f) actual_dt = 0.05f; 
        
        motor1.update_speed(actual_dt);
        motor2.update_speed(actual_dt);
        
        // Phase A: READY (Standby Menu)
        if (!race_running) {
            motor1.set_pwm_command(0.0f);
            motor2.set_pwm_command(0.0f);
            turn_active = false;
            turn_pre_hold = false;
            turn_settling = false;
            
            static int p_cnt = 0;
            if (++p_cnt >= 20) { // Print status every 1 second
                p_cnt = 0;
                dual_printf("\r[READY] Waiting for JS_FIRE... Set Speed: %.2f m/s   ", race_v_base);
            }
            ThisThread::sleep_for(50ms);
            break; // Skip control logic until race starts
        }

        // Turnaround trigger: immediately freeze first, then start in-place turning.
        if (race_turn_req && !turn_active && !turn_settling && !turn_pre_hold) {
            turn_pre_hold = true;
            turn_settling = false;
            turn_elapsed_s = 0.0f;
            turn_pre_hold_elapsed_s = 0.0f;
            turn_settle_elapsed_s = 0.0f;
            turn_start_p1 = motor1.get_raw_pulses();
            turn_start_p2 = motor2.get_raw_pulses();
            line_pid.reset();
            m1_pid.reset();
            m2_pid.reset();
            race_turn_req = false; // latch once
            dual_printf("\r\n[TURN] Freeze before turn for %.1fs.\n", TURN_PRE_HOLD_TIME_S);
        }

        // Pre-turn hold phase: keep still to settle before turning.
        if (turn_pre_hold) {
            turn_pre_hold_elapsed_s += actual_dt;
            motor1.set_pwm_command(0.0f);
            motor2.set_pwm_command(0.0f);
            if (turn_pre_hold_elapsed_s >= TURN_PRE_HOLD_TIME_S) {
                turn_pre_hold = false;
                turn_active = true;
                turn_elapsed_s = 0.0f;
                turn_start_p1 = motor1.get_raw_pulses();
                turn_start_p2 = motor2.get_raw_pulses();
                dual_printf("\r\n[TURN] Encoder 180 turn start. Target(avg): %d | PWM: %.2f\n",
                            TURN_TARGET_PULSE, TURN_PWM_CMD);
            } else {
                static int p_pre = 0;
                if (++p_pre >= 5) {
                    p_pre = 0;
                    dual_printf("\r[TURN] pre-hold... %.2f/%.2fs   ", turn_pre_hold_elapsed_s, TURN_PRE_HOLD_TIME_S);
                }
            }
            ThisThread::sleep_for(50ms);
            break;
        }

        // In-place turn phase: no line-following control while turning.
        if (turn_active) {
            turn_elapsed_s += actual_dt;
            int d1 = abs(motor1.get_raw_pulses() - turn_start_p1);
            int d2 = abs(motor2.get_raw_pulses() - turn_start_p2);
            int d_avg = (d1 + d2) / 2;

            // Pure in-place differential turn: one wheel backward, the other forward.
            motor1.set_pwm_command(-TURN_PWM_CMD);
            motor2.set_pwm_command(TURN_PWM_CMD);

            static int p_turn = 0;
            if (++p_turn >= 5) { // Print every ~250ms
                p_turn = 0;
                dual_printf("\r[TURN] p1:%d p2:%d avg:%d / target:%d t:%.2fs   ",
                            d1, d2, d_avg, TURN_TARGET_PULSE, turn_elapsed_s);
            }

            if (d_avg >= TURN_TARGET_PULSE || turn_elapsed_s >= TURN_TIMEOUT_S) {
                turn_active = false;
                motor1.set_pwm_command(0.0f);
                motor2.set_pwm_command(0.0f);
                line_pid.reset();
                m1_pid.reset();
                m2_pid.reset();
                if (turn_elapsed_s >= TURN_TIMEOUT_S) {
                    turn_settling = false;
                    dual_printf("\r\n[TURN] Timeout stop. Resume race process.\n");
                } else {
                    turn_settling = true;
                    turn_settle_elapsed_s = 0.0f;
                    dual_printf("\r\n[TURN] 180 reached. Enter settle hold for %.1fs.\n", TURN_SETTLE_TIME_S);
                }
            }

            ThisThread::sleep_for(50ms);
            break; // Skip normal line-following control while turning
        }

        // Post-turn settle phase: keep still to let chassis/sensors stabilize.
        if (turn_settling) {
            turn_settle_elapsed_s += actual_dt;
            motor1.set_pwm_command(0.0f);
            motor2.set_pwm_command(0.0f);
            if (turn_settle_elapsed_s >= TURN_SETTLE_TIME_S) {
                turn_settling = false;
                line_follower.reset();
                lsensor.reset_filter();
                line_pid.reset();
                m1_pid.reset();
                m2_pid.reset();
                dual_printf("\r\n[TURN] Settle done. Resume line-following.\n");
            } else {
                static int p_settle = 0;
                if (++p_settle >= 5) {
                    p_settle = 0;
                    dual_printf("\r[TURN] settling... %.2f/%.2fs   ", turn_settle_elapsed_s, TURN_SETTLE_TIME_S);
                }
            }
            ThisThread::sleep_for(50ms);
            break;
        }

        // Phase B: RUN (Tracking Logic)
        float sens_read[6] = {0};
        lsensor.read_processed_all(sens_read, 0);
        LineFollowOutput lf = line_follower.update(sens_read, actual_dt);
        float steer_correction = lf.steer;
        
        // Kinematic solution for differential drive (inverted mapping for current chassis wiring/orientation)
        // Target: Left wheel (v1) = Base + Correction, Right wheel (v2) = Base - Correction
        float target_v1 = race_v_base + steer_correction; // Left
        float target_v2 = race_v_base - steer_correction; // Right
        
        // Physical limits
        if (target_v1 < 0.0f) target_v1 = 0.0f;
        if (target_v1 > MAX_SPEED) target_v1 = MAX_SPEED;
        if (target_v2 < 0.0f) target_v2 = 0.0f;
        if (target_v2 > MAX_SPEED) target_v2 = MAX_SPEED;

        // Inner loop: Speed tracking
        float u1 = m1_pid.update(target_v1, motor1.get_speed_mps(), actual_dt);
        float u2 = m2_pid.update(target_v2, motor2.get_speed_mps(), actual_dt);
        
        motor1.set_pwm_command(u1);
        motor2.set_pwm_command(u2);

        // Telemetry
        static int p_cnt = 0;
        if (++p_cnt >= 10) {
            p_cnt = 0;
            const char* state_str = "TRACKING";
            if (lf.state == LineState::PRE_LOST) state_str = "PRE_LOST";
            else if (lf.state == LineState::LOST) state_str = "LOST";
            else if (lf.state == LineState::RECOVERING) state_str = "RECOVERING";
            dual_printf("\r[RUN][S2S3S4][%s] Pos:%.2f Corr:%.2f Conf:%.2f Side:%d | V(%.2f, %.2f) | S6:%.2f   ",
                   state_str, lf.line_pos, steer_correction, lf.confidence, lf.last_seen_side,
                   motor1.get_speed_mps(), motor2.get_speed_mps(), sens_read[5]);
        }

        ThisThread::sleep_for(50ms);
      }
      break;

      default:
      break;
    }
  }
  return 0;
}