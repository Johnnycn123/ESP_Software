#include "mbed.h"
#include "motor.hpp"
#include "pins.hpp"
#include "lsens.hpp"
#include "pid_controller.hpp"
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
  IDLE, TASK1, RACE
} task;

// Hardware object definitions
DigitalOut mdb_enable(MDB_ENABLE);
AnalogIn potL(POT_LIN); 
AnalogIn potR(POT_RIN);

InterruptIn jsfire(JS_FIRE);
InterruptIn js_up(JS_UP);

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
float race_v_base = 0.5f;           // Default race starting speed (0.5 m/s)
const float MAX_SPEED = 1.2f;       // Maximum real speed limit

// PID instances declaration with initial gains
PIDController m1_pid(0.6f, 5.0f, 0.0f, 0.0f, 1.0f);
PIDController m2_pid(0.6f, 5.0f, 0.0f, 0.0f, 1.0f);
PIDController line_pid(1.5f, 0.1f, 0.05f, -0.8f, 0.8f); // New Outer PID

// Instantiate the Bluetooth command parser with dependency injection
BleParser ble_parser(bt, m1_pid, m2_pid, line_pid, race_v_base);

// --- ISR Communication & Debounce Flags ---
volatile bool task_switch_req = false;
volatile bool race_start_req = false;
volatile uint64_t last_fire_time = 0;
volatile uint64_t last_up_time = 0;

// --- Race Global State ---
float last_line_pos = 0.0f; // Globalized to allow reset on each race start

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

// Start Race Interrupt (Minimalist & Debounced)
void isr_start_race(void) {
    uint64_t now = duration_cast<milliseconds>(rtos::Kernel::Clock::now().time_since_epoch()).count();
    
    if (now - last_up_time > 150) { // 150ms software debounce
        race_start_req = true;
        last_up_time = now;
    }
}

void toggle_dir(void) {
  motor1.toggle_dir();
  motor2.toggle_dir();
  return;
}

int main() {
  ThisThread::sleep_for(200ms);

  task = IDLE;
  mdb_enable = 1; 
  status_led = 0;
  motor1.set_dir(M1_FWD);
  motor2.set_dir(M2_FWD);
  // Use the HAL interface to ensure that the motor is at a standstill at power-up
  motor1.set_pwm_command(0.0f); 
  motor2.set_pwm_command(0.0f);
  lsensor.enable(0);

  // Bluetooth configuration
  bt.set_blocking(false);
  setup_bluetooth_name();

  // Set up interrupts
  jsfire.rise(&isr_toggle_state);
  js_up.rise(&isr_start_race); // Bind JS_UP to start race
  
  // Declare and start Timer outside the main loop
  static Timer loop_timer;
  loop_timer.start();

  while(1) {
    // 1. Handle Interrupt Requests (Execute in safe context)
    if (task_switch_req) {
        task_switch_req = false; // Clear flag
        printed = false;
        
        // Clear all control history
        m1_pid.reset();
        m2_pid.reset();
        line_pid.reset();
        
        // Reset race state
        race_running = false;
        last_line_pos = 0.0f; 

        // State machine transition
        if (task == IDLE) { task = TASK1; } 
        else if (task == TASK1) { task = RACE; } 
        else { task = IDLE; }
    }

    if (race_start_req) {
        race_start_req = false; // Clear flag
        if (task == RACE && !race_running) {
            race_running = true;
            line_pid.reset();     // Clear integral before launch
            last_line_pos = 0.0f; // Reset position history for a clean start
            dual_printf("\r\n\n[>>> RACE STARTED <<<] Target Speed: %.2f m/s\n", race_v_base);
        }
    }

    // 2. Call Bluetooth command parser
    ble_parser.process();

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

      case RACE: {
        if (!printed) {
          dual_printf("\r\n\n=== RACE MODE: READY ===\n");
          dual_printf("Speed: %.2f m/s | Send 'RV:x.x' via BLE to change.\n", race_v_base);
          dual_printf("Push Joystick UP to START.\n");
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
            
            static int p_cnt = 0;
            if (++p_cnt >= 20) { // Print status every 1 second
                p_cnt = 0;
                dual_printf("\r[READY] Waiting for JS_UP... Set Speed: %.2f m/s   ", race_v_base);
            }
            ThisThread::sleep_for(50ms);
            break; // Skip control logic until race starts
        }

        // Phase B: RUN (Tracking Logic)
        float sens_read[6] = {0};
        lsensor.read_all(sens_read, 0); 
        
        // Line detection: Weighted sum for line position (range approx -2.0 to 2.0)
        float sum = sens_read[0] + sens_read[1] + sens_read[2] + sens_read[3] + sens_read[4];
        float line_pos = 0.0f;
        
        if (sum > 0.05f) {
            line_pos = (sens_read[0]*(-2.0f) + sens_read[1]*(-1.0f) + sens_read[2]*(0.0f) + 
                        sens_read[3]*(1.0f)  + sens_read[4]*(2.0f)) / sum;
        } else {
            // Line-loss protection: Use the last known position
            line_pos = last_line_pos; 
        }

        // Reset outer integral when crossing the line center to avoid tail wagging
        if ((last_line_pos < 0.0f && line_pos >= 0.0f) || (last_line_pos > 0.0f && line_pos <= 0.0f)) {
            line_pid.reset(); 
        }
        last_line_pos = line_pos;

        // Steering correction calculation
        float steer_correction = line_pid.update(0.0f, line_pos, actual_dt);
        
        // Kinematic solution for differential drive
        // Target: Left wheel (v1) = Base - Correction, Right wheel (v2) = Base + Correction
        float target_v1 = race_v_base - steer_correction; // Left
        float target_v2 = race_v_base + steer_correction; // Right
        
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
            dual_printf("\r[RUN] Pos:%.2f Correction:%.2f | V(%.2f, %.2f) | S6:%.2f   ", 
                   line_pos, steer_correction, motor1.get_speed_mps(), motor2.get_speed_mps(), sens_read[5]);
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