#include "mbed.h"
#include "motor.hpp"
#include "pins.hpp"
#include "lsens.hpp"
#include "pid_controller.hpp"
#include "line_follower.hpp"
#include "turn_180.hpp"
#include "ble_parser.hpp"
#include "tuning_config.hpp"
/* #include "printy.hpp"
#include "C12832.h" */
#include <cmath>
#include <string.h>
#include <stdlib.h>
#include <cstdarg>
#include <rtos.h>
#include <chrono>

using namespace std::chrono;

volatile enum {
  IDLE, TASK1, TASK2, RACE
} task;

// Hardware object definitions
DigitalOut mdb_enable(MDB_ENABLE);
AnalogIn potL(POT_LIN); 
AnalogIn potR(POT_RIN);

InterruptIn jsfire(JS_FIRE);

// Set the motor PWM period to 50us (= 20 kHz)
const int MTR_PRD_US = tuning::kMotorPwmPeriodUs;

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
tuning::RuntimeTuning runtime_tuning = tuning::make_runtime_tuning();
const float MAX_SPEED = tuning::kMaxSpeed;       // Maximum real speed limit

namespace {
inline void apply_pid_options(PIDController& pid, const tuning::PidControllerConfig& cfg) {
  pid.set_derivative_limit(cfg.derivative_limit);
  pid.set_integral_limit(cfg.integral_limit);
  pid.set_anti_windup(cfg.anti_windup);
}

inline float clamp_loop_dt(float dt) { return (dt > 0.1f || dt <= 0.0f) ? 0.005f : dt; }
inline void motors_pwm_zero() {
  motor1.set_pwm_command(0.0f);
  motor2.set_pwm_command(0.0f);
}
inline void clamp_speed01(float& v) {
  if (v < 0.0f) v = 0.0f;
  else if (v > MAX_SPEED) v = MAX_SPEED;
}
// Signed clamp: allow inner wheel to brake/reverse during sharp turns.
inline void clamp_speed_signed(float& v) {
  if (v < -MAX_SPEED) v = -MAX_SPEED;
  else if (v > MAX_SPEED) v = MAX_SPEED;
}
}  // namespace

// PID instances declaration with initial gains
PIDController m1_pid(tuning::kLeftSpeedPid.gains.kp,
                     tuning::kLeftSpeedPid.gains.ki,
                     tuning::kLeftSpeedPid.gains.kd,
                     tuning::kLeftSpeedPid.out_min,
                     tuning::kLeftSpeedPid.out_max); // out: signed PWM [-1,1] for reverse/brake
PIDController m2_pid(tuning::kRightSpeedPid.gains.kp,
                     tuning::kRightSpeedPid.gains.ki,
                     tuning::kRightSpeedPid.gains.kd,
                     tuning::kRightSpeedPid.out_min,
                     tuning::kRightSpeedPid.out_max);
PIDController line_pid(tuning::kLinePid.gains.kp,
                       tuning::kLinePid.gains.ki,
                       tuning::kLinePid.gains.kd,
                       tuning::kLinePid.out_min,
                       tuning::kLinePid.out_max); // Outer PID

namespace {
inline void apply_runtime_tuning() {
  if (runtime_tuning.speed_gains_dirty) {
    m1_pid.set_gains(runtime_tuning.left_speed_gains.kp,
                     runtime_tuning.left_speed_gains.ki,
                     runtime_tuning.left_speed_gains.kd);
    m2_pid.set_gains(runtime_tuning.right_speed_gains.kp,
                     runtime_tuning.right_speed_gains.ki,
                     runtime_tuning.right_speed_gains.kd);
    runtime_tuning.speed_gains_dirty = false;
  }
  if (runtime_tuning.line_gains_dirty) {
    line_pid.set_gains(runtime_tuning.line_gains.kp,
                       runtime_tuning.line_gains.ki,
                       runtime_tuning.line_gains.kd);
    runtime_tuning.line_gains_dirty = false;
  }
}
}  // namespace

// --- ISR Communication & Debounce Flags ---
volatile bool task_switch_req = false;
volatile uint64_t last_fire_time = 0;

// Instantiate the Bluetooth command parser with dependency injection
BleParser ble_parser(bt, runtime_tuning, race_go_req, race_turn_req, task_switch_req);

// --- Race Global State ---
LineFollower line_follower(line_pid, tuning::kLineFollower);
Turn180Controller turn180(motor1, motor2, line_pid, m1_pid, m2_pid, race_turn_req);

void cease(void) {
  motor1.set_pwm_command(0.0f);
  motor2.set_pwm_command(0.0f);  
  task_switch_req = 1; 
}

// Mutex to protect serial write operations
static Mutex serial_mutex;

/** USB + non-blocking BLE; mutex + vsnprintf length cap. */
void dual_printf(const char* format, ...) {
  char buffer[256];
  va_list args;
  va_start(args, format);
  vsnprintf(buffer, sizeof(buffer), format, args);
  va_end(args);
  size_t len = strlen(buffer);
  serial_mutex.lock();
  pc.write(buffer, len);
  if (bt.writable()) bt.write(buffer, len);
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

int main() {
  ThisThread::sleep_for(200ms);

  line_follower.set_config(tuning::kLineFollower);

  task = IDLE;
  mdb_enable = 1; 
  status_led = 0;
  motor1.set_dir(M1_FWD);
  motor2.set_dir(M2_FWD);
  motors_pwm_zero();
  lsensor.enable_power_group(0);
  lsensor.set_lpf_alpha(tuning::kSensorProcessing.lpf_alpha);
  // Sensor black/white calibration table (example values, should be fine-tuned on real track).
  for (int i = 0; i < 6; ++i) {
    lsensor.set_calibration(i, tuning::kSensorProcessing.white_level[i], tuning::kSensorProcessing.black_level[i]);
  }
  apply_pid_options(m1_pid, tuning::kLeftSpeedPid);
  apply_pid_options(m2_pid, tuning::kRightSpeedPid);
  apply_pid_options(line_pid, tuning::kLinePid);

  // Bluetooth configuration
  bt.set_blocking(false);
  setup_bluetooth_name();

  // Set up interrupts
  jsfire.rise(&isr_toggle_state);
  
  // Declare and start Timer outside the main loop
  static Timer loop_timer;
  loop_timer.start();

  while(1) {
    auto start_race = [&]() {
        race_running = true;
        line_follower.reset();
        lsensor.reset_filter();
        line_pid.reset();     // Clear integral at launch to prevent residual error
        dual_printf("\r\n\n[>>> RACE STARTED <<<] Target Speed: %.2f m/s\n", runtime_tuning.race_base_speed);
        printed = true;       // Prevent printing the READY menu immediately
    };

    // change to switch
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
            // TASK2 -> RACE READY
            m1_pid.reset(); m2_pid.reset(); line_pid.reset();
            race_running = false;
            turn180.reset();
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
            turn180.reset();
            race_turn_req = false;
            line_follower.reset();
            task = IDLE;
        }
    }

    // 2. Call Bluetooth command parser
    ble_parser.process();
    apply_runtime_tuning();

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
        
        motors_pwm_zero();
        ThisThread::sleep_for(50ms);
      break;

      case TASK1: {
        if (!printed) {
          dual_printf("\r\n\nTask 1: True-DT PID Speed Control\n");
          printed = true;
        }
        
        // Calculate the real dt for this round (including printing and execution time)
        float actual_dt = clamp_loop_dt(std::chrono::duration<float>(loop_timer.elapsed_time()).count());
        loop_timer.reset();
        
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

        motors_pwm_zero();
        ThisThread::sleep_for(50ms);
      }
      break;

      case RACE: {
        if (!printed) {
          dual_printf("\r\n\n=== RACE MODE: READY ===\n");
          dual_printf("\rSpeed: %.2f m/s | Send 'RV:x.x' via BLE to change.\n", runtime_tuning.race_base_speed);
          dual_printf("\rFront sensors in control: S1,S2,S3,S4,S5 (S6 unused).\n");
          dual_printf("\rPush JS_FIRE (Center) or send 'GO' via BLE to START.\n");
          dual_printf("\rDuring RUN, BLE 'TURN': 0.5s calm, encoder 180, 0.5s calm, then track.\n");
          printed = true;
        }
        
        float actual_dt = clamp_loop_dt(std::chrono::duration<float>(loop_timer.elapsed_time()).count());
        loop_timer.reset();
        
        motor1.update_speed(actual_dt);
        motor2.update_speed(actual_dt);
        
        // Phase A: READY (Standby Menu)
        if (!race_running) {
            motors_pwm_zero();
            turn180.reset();

            static int p_cnt = 0;
            if (++p_cnt >= 20) { // Print status every 1 second
                p_cnt = 0;
                dual_printf("\r[READY] Waiting for JS_FIRE... Set Speed: %.2f m/s   ", runtime_tuning.race_base_speed);
            }
            ThisThread::sleep_for(50ms);
            break; // Skip control logic until race starts
        }

        if (turn180.step_while_racing(actual_dt)) {
            ThisThread::sleep_for(50ms);
            break;
        }

        // Phase B: RUN (Tracking Logic)
        float sens_read[6] = {0};
        lsensor.read_processed_all(sens_read, 0);
        LineFollowOutput lf = line_follower.update(sens_read, actual_dt);
        float steer_correction = lf.steer;

        // Differential-drive mapping: scale steer by kSteerGain so it shares units (m/s) with base speed.
        // Allow inner wheel to brake/reverse on sharp turns to avoid the chassis being "pushed sideways".
        float diff = steer_correction * tuning::kSteerGain;
        float target_v1 = runtime_tuning.race_base_speed + diff;
        float target_v2 = runtime_tuning.race_base_speed - diff;
        clamp_speed_signed(target_v1);
        clamp_speed_signed(target_v2);

        // Inner loop: Speed tracking (signed; negative target -> reverse).
        float u1 = m1_pid.update(target_v1, motor1.get_speed_mps(), actual_dt);
        float u2 = m2_pid.update(target_v2, motor2.get_speed_mps(), actual_dt);

        motor1.set_pwm_command(u1);
        motor2.set_pwm_command(u2);

        // Telemetry: throttle by elapsed wall time so it works across loop-rate changes.
        static int p_cnt = 0;
        const int kPrintEvery = (tuning::kRaceTelemetryMs / tuning::kRaceLoopPeriodMs);
        if (++p_cnt >= kPrintEvery) {
            p_cnt = 0;
            dual_printf("\r[RUN][S1-S5] Pos:%.2f Corr:%.2f Conf:%.2f Side:%d | V(%.2f, %.2f) | S6:%.2f   ",
                   lf.line_pos, steer_correction, lf.confidence, lf.last_seen_side,
                   motor1.get_speed_mps(), motor2.get_speed_mps(), sens_read[5]);
        }

        ThisThread::sleep_for(std::chrono::milliseconds(tuning::kRaceLoopPeriodMs));
      }
      break;

      default:
      break;
    }
  }
  return 0;
}
