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
  IDLE, /* TASK1, TASK2, */ RACE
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
volatile bool race_turn_req = false; // BLE "t" request flag
tuning::RuntimeTuning runtime_tuning = tuning::make_runtime_tuning();
const float MAX_SPEED = tuning::kMaxSpeed;       // Maximum real speed limit

namespace {
inline void apply_pid_options(PIDController& pid, const tuning::PidControllerConfig& cfg) {
  pid.set_derivative_limit(cfg.derivative_limit);
  pid.set_integral_limit(cfg.integral_limit);
  pid.set_anti_windup(cfg.anti_windup);
}

inline float clamp_loop_dt(float dt) {
  const float nominal_dt = static_cast<float>(tuning::kRaceLoopPeriodMs) * 0.001f;
  if (dt > 0.1f || dt <= 0.0f) return nominal_dt;
  if (dt < nominal_dt * 0.5f) return nominal_dt;
  return dt;
}
inline void wait_until_race_period(Timer& timer) {
  const auto period = std::chrono::milliseconds(tuning::kRaceLoopPeriodMs);
  while (timer.elapsed_time() < period) {
    // Keep the RUN loop on the requested sub-RTOS-tick cadence. A normal
    // sleep_for(1ms) adds a full tick after computation and turns 1 ms into
    // roughly 2 ms on this target.
  }
}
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
inline float clamp_unit(float v) {
  if (v > 1.0f) return 1.0f;
  if (v < -1.0f) return -1.0f;
  return v;
}
// Speed PID update accumulator. Motor::update_speed() internally reports a
// short rolling-window velocity, so the PID can still execute every 1 ms.
float race_speed_sense_accum = 0.0f;
float race_steer_cmd = 0.0f;
float race_target_v1_cmd = 0.0f;
float race_target_v2_cmd = 0.0f;
float race_u1_cmd = 0.0f;
float race_u2_cmd = 0.0f;
float race_reverse_damp_timer_s = 0.0f;
int race_reverse_damp_sign = 0;
int race_lookahead_sign = 0;
float race_run_time_s = 0.0f;
float race_load_detect_timer_s = 0.0f;
float race_load_release_timer_s = 0.0f;
float race_load_speed_cap = tuning::kMaxSpeed;
bool race_load_governor_active = false;
float race_dt_sum_ms = 0.0f;
float race_dt_max_ms = 0.0f;
int race_dt_samples = 0;
int race_dt_overruns = 0;
int race_steer_slew_hits = 0;
int race_target_slew_hits = 0;
int race_motor_pid_updates = 0;
int race_reverse_damp_hits = 0;
bool race_turn180_completed = false;
bool race_auto_stop_return_acquired = false;
int race_auto_stop_acquire_frames = 0;
int race_auto_stop_lost_frames = 0;

inline float slew_limit(float desired, float& current, float rate_per_s, float dt, bool& limited) {
  if (dt <= 0.0f || rate_per_s <= 0.0f) {
    current = desired;
    return current;
  }

  const float max_step = rate_per_s * dt;
  const float delta = desired - current;
  if (delta > max_step) {
    current += max_step;
    limited = true;
  } else if (delta < -max_step) {
    current -= max_step;
    limited = true;
  } else {
    current = desired;
  }
  return current;
}

inline void reset_auto_stop_state() {
  race_turn180_completed = false;
  race_auto_stop_return_acquired = false;
  race_auto_stop_acquire_frames = 0;
  race_auto_stop_lost_frames = 0;
}

inline int count_dark_front_sensors(const float sensors[6]) {
  int count = 0;
  for (int i = 0; i < 5; ++i) {
    if (sensors[i] <= tuning::kAutoStopLostSensorThreshold) {
      ++count;
    }
  }
  return count;
}

inline float front_sensor_confidence(const float sensors[6]) {
  return sensors[0] + sensors[1] + sensors[2] + sensors[3] + sensors[4];
}

inline bool auto_stop_return_track_stable(const LineFollowOutput& lf,
                                          float lead_pos_abs,
                                          float s3,
                                          float s6) {
  return lf.state == LineState::TRACKING &&
         lf.confidence >= tuning::kAutoStopAcquireConfidence &&
         lead_pos_abs <= tuning::kAutoStopAcquirePos &&
         s3 >= tuning::kAutoStopAcquireS3 &&
         s6 >= tuning::kAutoStopAcquireS6;
}

inline bool auto_stop_return_line_lost(const float sensors[6],
                                       const LineFollowOutput& lf,
                                       float s3,
                                       float s6,
                                       float target_diff_abs,
                                       float wheel_diff_abs) {
  if (lf.state == LineState::FLOOD) {
    return false;
  }
  return front_sensor_confidence(sensors) <= tuning::kAutoStopLostFrontConfidence &&
         count_dark_front_sensors(sensors) >= tuning::kAutoStopLostDarkFrontSensors &&
         s3 <= tuning::kAutoStopLostS3Max &&
         s6 <= tuning::kAutoStopLostS6Max &&
         target_diff_abs <= tuning::kAutoStopStraightTargetDiffMax &&
         wheel_diff_abs <= tuning::kAutoStopStraightWheelDiffMax;
}

inline void reset_race_control_state() {
  race_speed_sense_accum = 0.0f;
  race_steer_cmd = 0.0f;
  race_target_v1_cmd = 0.0f;
  race_target_v2_cmd = 0.0f;
  race_u1_cmd = 0.0f;
  race_u2_cmd = 0.0f;
  race_reverse_damp_timer_s = 0.0f;
  race_reverse_damp_sign = 0;
  race_lookahead_sign = 0;
  race_run_time_s = 0.0f;
  race_load_detect_timer_s = 0.0f;
  race_load_release_timer_s = 0.0f;
  race_load_speed_cap = tuning::kMaxSpeed;
  race_load_governor_active = false;
  motor1.reset_speed_estimator();
  motor2.reset_speed_estimator();
}

inline void update_load_governor(float dt,
                                 float line_pos,
                                 float steer_correction,
                                 float corner_intensity,
                                 LineState line_state,
                                 float target_v1,
                                 float target_v2,
                                 float speed_v1,
                                 float speed_v2,
                                 float u1,
                                 float u2) {
  if (!runtime_tuning.load_governor_enabled) {
    race_load_detect_timer_s = 0.0f;
    race_load_release_timer_s = 0.0f;
    race_load_speed_cap = tuning::kMaxSpeed;
    race_load_governor_active = false;
    return;
  }

  const float target_avg = 0.5f * (target_v1 + target_v2);
  const float speed_avg = 0.5f * (speed_v1 + speed_v2);
  const float pwm_avg = 0.5f * (std::fabs(u1) + std::fabs(u2));
  const bool straight_sample =
      line_state == LineState::TRACKING &&
      std::fabs(line_pos) <= tuning::kLoadGovernorStraightPos &&
      std::fabs(steer_correction) <= tuning::kLoadGovernorStraightSteer &&
      corner_intensity <= tuning::kLoadGovernorStraightCorner &&
      target_v1 > 0.0f && target_v2 > 0.0f;

  const bool can_detect =
      race_run_time_s >= tuning::kLoadGovernorStartGraceS &&
      straight_sample &&
      target_avg >= tuning::kLoadGovernorMinTarget &&
      speed_avg >= tuning::kLoadGovernorMinActualSpeed;
  const bool overloaded =
      can_detect &&
      pwm_avg > tuning::kLoadGovernorPwmLimit &&
      (target_avg - speed_avg) > tuning::kLoadGovernorSpeedError;

  if (overloaded) {
    race_load_detect_timer_s += dt;
    race_load_release_timer_s = 0.0f;
  } else if (straight_sample && race_load_governor_active &&
             pwm_avg < tuning::kLoadGovernorReleasePwm &&
             speed_avg > (target_avg - tuning::kLoadGovernorSpeedError)) {
    race_load_release_timer_s += dt;
    race_load_detect_timer_s = 0.0f;
  } else if (straight_sample) {
    race_load_detect_timer_s = 0.0f;
    race_load_release_timer_s = 0.0f;
  }

  if (race_load_detect_timer_s >= tuning::kLoadGovernorDetectS) {
    race_load_governor_active = true;
  }
  if (race_load_release_timer_s >= tuning::kLoadGovernorReleaseS) {
    race_load_governor_active = false;
  }

  if (race_load_governor_active && straight_sample) {
    if (pwm_avg > tuning::kLoadGovernorPwmLimit) {
      const float overload =
          (pwm_avg - tuning::kLoadGovernorPwmLimit) /
          (1.0f - tuning::kLoadGovernorPwmLimit);
      race_load_speed_cap -= tuning::kLoadGovernorDropPerS * overload * dt;
    } else if (pwm_avg < tuning::kLoadGovernorReleasePwm) {
      race_load_speed_cap += tuning::kLoadGovernorRecoverPerS * dt;
    }
  } else if (!race_load_governor_active) {
    race_load_speed_cap += tuning::kLoadGovernorRecoverPerS * dt;
  }

  if (race_load_speed_cap < tuning::kLoadGovernorMinCap) {
    race_load_speed_cap = tuning::kLoadGovernorMinCap;
  } else if (race_load_speed_cap > tuning::kMaxSpeed) {
    race_load_speed_cap = tuning::kMaxSpeed;
  }
}

inline void reset_race_loop_stats() {
  race_dt_sum_ms = 0.0f;
  race_dt_max_ms = 0.0f;
  race_dt_samples = 0;
  race_dt_overruns = 0;
  race_steer_slew_hits = 0;
  race_target_slew_hits = 0;
  race_motor_pid_updates = 0;
  race_reverse_damp_hits = 0;
}

inline void record_race_loop_dt(float dt) {
  const float dt_ms = dt * 1000.0f;
  race_dt_sum_ms += dt_ms;
  if (dt_ms > race_dt_max_ms) race_dt_max_ms = dt_ms;
  ++race_dt_samples;

  const float overrun_ms = static_cast<float>(tuning::kRaceLoopPeriodMs) + 0.35f;
  if (dt_ms > overrun_ms) ++race_dt_overruns;
}

inline void snapshot_and_reset_race_loop_stats(float& avg_ms, float& max_ms, int& overruns,
                                               int& steer_slew_hits, int& target_slew_hits,
                                               int& motor_pid_updates, int& reverse_damp_hits) {
  avg_ms = (race_dt_samples > 0) ? (race_dt_sum_ms / static_cast<float>(race_dt_samples)) : 0.0f;
  max_ms = race_dt_max_ms;
  overruns = race_dt_overruns;
  steer_slew_hits = race_steer_slew_hits;
  target_slew_hits = race_target_slew_hits;
  motor_pid_updates = race_motor_pid_updates;
  reverse_damp_hits = race_reverse_damp_hits;
  reset_race_loop_stats();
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
  char buffer[384];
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
  lsensor.set_strobe_settle_us(tuning::kSensorProcessing.strobe_settle_us);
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
        race_speed_sense_accum = 0.0f;
        reset_race_control_state();
        reset_auto_stop_state();
        reset_race_loop_stats();
        lsensor.reset_filter();
        line_pid.reset();     // Clear integral at launch to prevent residual error
        m1_pid.reset();
        m2_pid.reset();
        loop_timer.reset();
        dual_printf("\r\n\n[>>> RACE STARTED <<<] Target Speed: %.2f m/s\n", runtime_tuning.race_base_speed);
        printed = true;       // Prevent printing the READY menu immediately
    };

    // change to switch
    // 1. Handle Interrupt Requests (Execute in safe context)
    if (task_switch_req) {
        task_switch_req = false; // Clear flag
        printed = false;
        
        // Single Button State Machine logic
        // [TEST MODE] Only IDLE and RACE are kept; TASK1/TASK2 commented out for testing.
        if (task == IDLE) {
            // IDLE -> RACE READY (skip TASK1/TASK2 in test mode)
            m1_pid.reset(); m2_pid.reset(); line_pid.reset();
            race_speed_sense_accum = 0.0f;
            reset_race_control_state();
            reset_auto_stop_state();
            reset_race_loop_stats();
            race_running = false;
            turn180.reset();
            race_turn_req = false;
            line_follower.reset();
            task = RACE;
        }
        /*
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
        */
        else if (task == RACE && !race_running) {
            // State 3: RACE READY -> RACE RUN (Full speed start!)
            start_race();
        } 
        else if (task == RACE && race_running) {
            // State 4: RACE RUN -> IDLE (Emergency stop, return to start)
            m1_pid.reset(); m2_pid.reset(); line_pid.reset();
            race_speed_sense_accum = 0.0f;
            reset_race_control_state();
            reset_auto_stop_state();
            reset_race_loop_stats();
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

      /* [TEST MODE] TASK1/TASK2 disabled for testing. Only IDLE and RACE are active.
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
      */

      case RACE: {
        if (!printed) {
          dual_printf("\r\n\n=== RACE MODE: READY ===\n");
          dual_printf("\rSpeed: %.2f m/s | Send 'RV:x.x' via BLE to change.\n", runtime_tuning.race_base_speed);
          dual_printf("\rLoad governor: %s | Send 'LG:1' / 'LG:0' via BLE.\n",
                      runtime_tuning.load_governor_enabled ? "ON" : "OFF");
          dual_printf("\rSerial log: %s | Send 'LOG:1' / 'LOG:0' via BLE.\n",
                      runtime_tuning.serial_verbose_enabled ? "FULL" : "SHORT");
          dual_printf("\rIR emitters: continuous all-on scan; S1-S5 steer, S6 look-ahead.\n");
          dual_printf("\rFront sensors in control: S1-S5; S6 schedules look-ahead speed.\n");
          dual_printf("\rPush JS_FIRE (Center) or send 'GO' via BLE to START.\n");
          dual_printf("\rDuring RUN, BLE 't': 0.1s stop, encoder 180, 0.1s stop, then track.\n");
          dual_printf("\rAfter completed 't', reacquire return line, then line-loss triggers immediate stop.\n");
          printed = true;
        }
        
        float actual_dt = clamp_loop_dt(std::chrono::duration<float>(loop_timer.elapsed_time()).count());
        loop_timer.reset();
        
        race_speed_sense_accum += actual_dt;
        bool speed_feedback_refreshed = false;
        float speed_feedback_dt = race_speed_sense_accum;
        if (!race_running || race_speed_sense_accum >= tuning::kSpeedSensePeriodS) {
            motor1.update_speed(race_speed_sense_accum);
            motor2.update_speed(race_speed_sense_accum);
            speed_feedback_dt = race_speed_sense_accum;
            race_speed_sense_accum = 0.0f;
            speed_feedback_refreshed = true;
        }
        
        // Phase A: READY (Standby Menu)
        if (!race_running) {
            motors_pwm_zero();
            reset_race_control_state();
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
            if (turn180.take_completed()) {
                race_turn180_completed = true;
                race_auto_stop_return_acquired = false;
                race_auto_stop_acquire_frames = 0;
                race_auto_stop_lost_frames = 0;
                dual_printf("\r\n[TURN180] Complete. Auto-stop waiting for return track.\n");
            }
            reset_race_control_state();
            wait_until_race_period(loop_timer);
            break;
        }

        // Phase B: RUN (Tracking Logic)
        record_race_loop_dt(actual_dt);
        race_run_time_s += actual_dt;
        float sens_read[6] = {0};
        lsensor.read_processed_all(sens_read, 0);
        LineFollowOutput lf = line_follower.update(sens_read, actual_dt);
        const float s6 = sens_read[5];
        const float s3 = sens_read[2];

        float lookahead_steer = 0.0f;
        float lookahead_turn =
            (tuning::kLookAheadSteerHigh - s6) /
            (tuning::kLookAheadSteerHigh - tuning::kLookAheadSteerLow);
        if (lookahead_turn > 1.0f) lookahead_turn = 1.0f;
        if (lookahead_turn < 0.0f) lookahead_turn = 0.0f;
        const float lead_pos_abs = fabs(lf.line_pos);

        float pos_corner = (lead_pos_abs - tuning::kCornerModeLowPos) /
                           (tuning::kCornerModeFullPos - tuning::kCornerModeLowPos);
        if (pos_corner > 1.0f) pos_corner = 1.0f;
        if (pos_corner < 0.0f) pos_corner = 0.0f;
        float corner_intensity = (lookahead_turn > pos_corner) ? lookahead_turn : pos_corner;
        if (lf.state != LineState::TRACKING && lead_pos_abs > tuning::kCornerModeLowPos) {
            corner_intensity = 1.0f;
        }

        if (tuning::kAutoStopAfterTurnEnabled && race_turn180_completed) {
            const float auto_stop_target_diff_abs = fabs(race_target_v1_cmd - race_target_v2_cmd);
            const float auto_stop_wheel_diff_abs =
                fabs(motor1.get_speed_mps() - motor2.get_speed_mps());
            if (!race_auto_stop_return_acquired) {
                if (auto_stop_return_track_stable(lf, lead_pos_abs, s3, s6)) {
                    ++race_auto_stop_acquire_frames;
                    if (race_auto_stop_acquire_frames >= tuning::kAutoStopAcquireFrames) {
                        race_auto_stop_return_acquired = true;
                        race_auto_stop_lost_frames = 0;
                        dual_printf("\r\n[AUTO STOP] Return track acquired. Watching for start-line loss.\n");
                    }
                } else {
                    race_auto_stop_acquire_frames = 0;
                }
            } else if (auto_stop_return_line_lost(sens_read, lf, s3, s6,
                                                  auto_stop_target_diff_abs,
                                                  auto_stop_wheel_diff_abs)) {
                ++race_auto_stop_lost_frames;
            } else {
                race_auto_stop_lost_frames = 0;
            }

            if (race_auto_stop_lost_frames >= tuning::kAutoStopLostConfirmFrames) {
                const int confirmed_lost_frames = race_auto_stop_lost_frames;
                const float stop_front_conf = front_sensor_confidence(sens_read);
                motors_pwm_zero();
                m1_pid.reset();
                m2_pid.reset();
                line_pid.reset();
                race_speed_sense_accum = 0.0f;
                reset_race_control_state();
                reset_race_loop_stats();
                reset_auto_stop_state();
                turn180.reset();
                race_turn_req = false;
                race_running = false;
                line_follower.reset();
                task = IDLE;
                printed = false;
                dual_printf("\r\n[AUTO STOP] Return start-line loss. frames=%d Cf%.2f S3%.2f S6%.2f Td%.2f Wd%.2f immediate motor zero.\n",
                            confirmed_lost_frames, stop_front_conf, s3, s6,
                            auto_stop_target_diff_abs, auto_stop_wheel_diff_abs);
                break;
            }
        }

        if (lookahead_turn <= tuning::kLookAheadSignReleaseTurn ||
            lf.state == LineState::FLOOD) {
            race_lookahead_sign = 0;
        }
        if (lookahead_turn > 0.0f && lf.state != LineState::FLOOD &&
            lead_pos_abs > tuning::kLookAheadSteerMinPos) {
            float pos_ramp = (lead_pos_abs - tuning::kLookAheadSteerMinPos) /
                             (tuning::kLookAheadSteerFullPos - tuning::kLookAheadSteerMinPos);
            if (pos_ramp > 1.0f) pos_ramp = 1.0f;
            if (pos_ramp < 0.0f) pos_ramp = 0.0f;
            const float mag = tuning::kLookAheadSteerMax * lookahead_turn * pos_ramp;
            int lookahead_sign = race_lookahead_sign;
            if (lf.line_pos > tuning::kLookAheadSignSwitchPos) {
                lookahead_sign = -1;
            } else if (lf.line_pos < -tuning::kLookAheadSignSwitchPos) {
                lookahead_sign = 1;
            } else if (lookahead_sign == 0) {
                lookahead_sign = (lf.line_pos > 0.0f) ? -1 : 1;
            }
            race_lookahead_sign = lookahead_sign;
            lookahead_steer = static_cast<float>(lookahead_sign) * mag;
        }

        float desired_steer = lf.steer + lookahead_steer;
        if (desired_steer > tuning::kLinePid.out_max) desired_steer = tuning::kLinePid.out_max;
        if (desired_steer < tuning::kLinePid.out_min) desired_steer = tuning::kLinePid.out_min;
        if (race_reverse_damp_timer_s > 0.0f) {
            race_reverse_damp_timer_s -= actual_dt;
            if (race_reverse_damp_timer_s <= 0.0f) {
                race_reverse_damp_timer_s = 0.0f;
                race_reverse_damp_sign = 0;
            }
        }

        const int desired_steer_sign =
            (desired_steer > 0.0f) ? 1 : ((desired_steer < 0.0f) ? -1 : 0);
        const bool hard_reversal =
            corner_intensity >= tuning::kReverseDampingCornerMin &&
            desired_steer_sign != 0 &&
            race_steer_cmd * desired_steer < 0.0f &&
            std::fabs(race_steer_cmd) >= tuning::kReverseDampingPrevSteer &&
            std::fabs(desired_steer) >= tuning::kReverseDampingNewSteer;
        if (hard_reversal &&
            (race_reverse_damp_timer_s <= 0.0f ||
             race_reverse_damp_sign != desired_steer_sign)) {
            race_reverse_damp_timer_s = tuning::kReverseDampingHoldS;
            race_reverse_damp_sign = desired_steer_sign;
            ++race_reverse_damp_hits;
        }
        if (race_reverse_damp_timer_s > 0.0f &&
            desired_steer_sign == race_reverse_damp_sign &&
            std::fabs(desired_steer) > tuning::kReverseDampingOppositeCap) {
            desired_steer = (desired_steer > 0.0f)
                ? tuning::kReverseDampingOppositeCap
                : -tuning::kReverseDampingOppositeCap;
        }
        bool steer_slew_limited = false;
        const float steer_slew_rate =
            tuning::kSteerCorrectionSlewPerS +
            corner_intensity *
                (tuning::kCornerSteerCorrectionSlewPerS - tuning::kSteerCorrectionSlewPerS);
        float steer_correction = slew_limit(desired_steer, race_steer_cmd,
                                            steer_slew_rate,
                                            actual_dt, steer_slew_limited);
        if (steer_slew_limited) ++race_steer_slew_hits;

        // Corner-aware base speed: slow down proportionally to how far off-line we
        // are, so the chassis can physically negotiate tight curves. Floor at
        // kCornerMinScale to keep some momentum even mid-curve.
        const float pos_abs = std::fabs(lf.line_pos);
        float corner_scale = 1.0f - tuning::kCornerSlowdownGain * pos_abs;
        if (corner_scale < tuning::kCornerMinScale) corner_scale = tuning::kCornerMinScale;

        // Look-ahead slowdown via S6 (forward sensor). When S6 starts dropping,
        // a curve is imminent even though S1-S5 may still report Pos ~ 0. We
        // brake proactively so the chassis is already slow when the corner
        // arrives — buying time for the inner wheel to physically reverse.
        float lookahead_scale =
            (s6 - tuning::kLookAheadLow) / (tuning::kLookAheadHigh - tuning::kLookAheadLow);
        if (lookahead_scale > 1.0f) lookahead_scale = 1.0f;
        if (lookahead_scale < tuning::kLookAheadMinScale) lookahead_scale = tuning::kLookAheadMinScale;

        // Slowdown side: take the more conservative of position vs look-ahead.
        const float slowdown_scale = (corner_scale < lookahead_scale) ? corner_scale : lookahead_scale;

        // Boost side: S3/S6 sensor gate + soft position fade.
        // Boost weight fades from 1 to 0 across the position window. S6 still
        // ramps the maximum boost scale, so speed tapers before the corner.
        const bool boost_sensor_gate = (lf.state == LineState::TRACKING) &&
                                       (s3 > tuning::kStraightS3Thresh) &&
                                       (s6 > tuning::kStraightS6Thresh);
        float boost_weight = 0.0f;
        if (boost_sensor_gate) {
            if (pos_abs <= tuning::kStraightBoostFullPos) {
                boost_weight = 1.0f;
            } else if (pos_abs < tuning::kStraightBoostOffPos) {
                boost_weight = (tuning::kStraightBoostOffPos - pos_abs) /
                               (tuning::kStraightBoostOffPos - tuning::kStraightBoostFullPos);
            }
        }

        float boost_scale = 1.0f;
        if (boost_weight > 0.0f) {
            const float ramp_t = (s6 - tuning::kStraightS6Thresh) /
                                 (1.0f - tuning::kStraightS6Thresh);
            // ramp_t in [0, 1]; clamped just in case S6 reads slightly above 1.0.
            const float t = (ramp_t > 1.0f) ? 1.0f : (ramp_t < 0.0f ? 0.0f : ramp_t);
            boost_scale = 1.0f + (tuning::kStraightBoostScale - 1.0f) * t;
        }

        // Final scale: blend between conservative slowdown and boost. This
        // keeps straight speed high without a Base cliff when |P| flickers.
        const float effective_scale =
            slowdown_scale + boost_weight * (boost_scale - slowdown_scale);
        float dynamic_base = runtime_tuning.race_base_speed * effective_scale;
        if (dynamic_base > race_load_speed_cap) {
            dynamic_base = race_load_speed_cap;
        }

        // Differential-drive mapping. Aggressive policy (chassis verified to
        // tolerate fast direction reversal):
        //  - kSteerGain = 1.0 so steer is in m/s units of differential
        //  - inner wheel target may go negative (active braking / reverse)
        //  - inner loop PWM may go negative (motor reverses; H-bridge handles
        //    direction switching)
        // Net effect: yaw moment in tight curves can far exceed what a
        // forward-only differential allowed, while straight-line behaviour
        // is unchanged (steer ≈ 0 -> both wheels at base).
        float diff = steer_correction * tuning::kSteerGain;
        float target_v1 = dynamic_base + diff;
        float target_v2 = dynamic_base - diff;

        // Per-wheel TARGET-level trim. Applied BEFORE the inner PID so the
        // inner loop closes on a deliberately asymmetric target — necessary
        // because PWM-level trim is fully cancelled by the inner PID's
        // integral term at sub-saturated speeds. Target trim creates a real
        // encoder-visible speed offset, useful for compensating wheel-radius
        // mismatch and other low-speed drift sources. Tunable via BLE T1:/T2:.
        target_v1 *= runtime_tuning.motor1_trim;
        target_v2 *= runtime_tuning.motor2_trim;

        clamp_speed_signed(target_v1);
        clamp_speed_signed(target_v2);

        bool target_slew_limited = false;
        const float target_slew_rate =
            tuning::kWheelTargetSlewPerS +
            corner_intensity *
                (tuning::kCornerWheelTargetSlewPerS - tuning::kWheelTargetSlewPerS);
        target_v1 = slew_limit(target_v1, race_target_v1_cmd,
                               target_slew_rate,
                               actual_dt, target_slew_limited);
        target_v2 = slew_limit(target_v2, race_target_v2_cmd,
                               target_slew_rate,
                               actual_dt, target_slew_limited);
        if (target_slew_limited) ++race_target_slew_hits;

        // Inner loop: speed tracking with full ±1 PWM authority. PID output is
        // already clamped by its own out_min/out_max (=±1.0), so no further
        // Output remains signed, so the motor can still reverse when commanded.
        if (speed_feedback_refreshed) {
            race_u1_cmd = m1_pid.update(target_v1, motor1.get_speed_mps(), speed_feedback_dt);
            race_u2_cmd = m2_pid.update(target_v2, motor2.get_speed_mps(), speed_feedback_dt);
            ++race_motor_pid_updates;
        }
        float steer_norm = steer_correction / tuning::kLinePid.out_max;
        if (steer_norm > 1.0f) steer_norm = 1.0f;
        if (steer_norm < -1.0f) steer_norm = -1.0f;
        const float turn_torque_kick = tuning::kCornerTorqueKick * corner_intensity * steer_norm;
        float u1 = clamp_unit(race_u1_cmd + turn_torque_kick);
        float u2 = clamp_unit(race_u2_cmd - turn_torque_kick);

        motor1.set_pwm_command(u1);
        motor2.set_pwm_command(u2);
        update_load_governor(actual_dt, lf.line_pos, steer_correction, corner_intensity,
                             lf.state, target_v1, target_v2,
                             motor1.get_speed_mps(), motor2.get_speed_mps(),
                             u1, u2);

        // Telemetry: throttle by elapsed wall time so it works across loop-rate changes.
        static int p_cnt = 0;
        const int telemetry_ms = runtime_tuning.serial_verbose_enabled
                                     ? tuning::kRaceTelemetryMs
                                     : tuning::kRaceShortTelemetryMs;
        const int kPrintEvery = (telemetry_ms / tuning::kRaceLoopPeriodMs);
        if (++p_cnt >= kPrintEvery) {
            p_cnt = 0;
            const char* state_str = "TRK";
            if (lf.state == LineState::PRE_LOST) {
                state_str = "PRL";
            } else if (lf.state == LineState::FLOOD) {
                state_str = "FLD";
            }
            // Base-scale source: 'B' = boost (straight, soft-ramped),
            //                     'P' = position slowdown, 'L' = look-ahead slowdown.
            const char scale_src = (lf.state == LineState::FLOOD) ? 'F' :
                ((boost_weight > 0.01f) ? 'B' : ((corner_scale <= lookahead_scale) ? 'P' : 'L'));
            float dt_avg_ms = 0.0f;
            float dt_max_ms = 0.0f;
            int dt_overruns = 0;
            int steer_slew_hits = 0;
            int target_slew_hits = 0;
            int motor_pid_updates = 0;
            int reverse_damp_hits = 0;
            snapshot_and_reset_race_loop_stats(dt_avg_ms, dt_max_ms, dt_overruns,
                                               steer_slew_hits, target_slew_hits,
                                               motor_pid_updates, reverse_damp_hits);
            if (runtime_tuning.serial_verbose_enabled) {
                dual_printf("\r[RUN][%s] P%.2f C%.2f B%.2f%c Cf%.2f | T(%.2f,%.2f) V(%.2f,%.2f) U(%.2f,%.2f) | S3 %.2f S6 %.2f Sc %.2f/%.2f Bw%.2f La%.2f Ci%.2f Q%.2f Ld%d/%.2f Rd%d As%d/%d/%d Sd%.2f/%.2f Dt%.1f/%.1f/%.1f O%d Sl%d/%d M%d   ",
                       state_str, lf.line_pos, steer_correction,
                       dynamic_base, scale_src, lf.confidence,
                       target_v1, target_v2,
                       motor1.get_speed_mps(), motor2.get_speed_mps(), u1, u2,
                       s3, s6, corner_scale, lookahead_scale, boost_weight,
                       lookahead_steer, corner_intensity, turn_torque_kick,
                       race_load_governor_active ? 1 : 0, race_load_speed_cap,
                       reverse_damp_hits,
                       race_auto_stop_return_acquired ? 1 : 0,
                       race_auto_stop_acquire_frames,
                       race_auto_stop_lost_frames,
                       fabs(race_target_v1_cmd - race_target_v2_cmd),
                       fabs(motor1.get_speed_mps() - motor2.get_speed_mps()),
                       actual_dt * 1000.0f, dt_avg_ms, dt_max_ms, dt_overruns,
                       steer_slew_hits, target_slew_hits, motor_pid_updates);
            } else {
                dual_printf("\r[RUN] %s P%.2f V%.2f/%.2f B%.2f%c Ld%d O%d   ",
                       state_str, lf.line_pos,
                       motor1.get_speed_mps(), motor2.get_speed_mps(),
                       dynamic_base, scale_src,
                       race_load_governor_active ? 1 : 0,
                       dt_overruns);
            }
        }

        wait_until_race_period(loop_timer);
      }
      break;

      default:
      break;
    }
  }
  return 0;
}
