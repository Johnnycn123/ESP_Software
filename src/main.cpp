#include "mbed.h"
#include "motor.hpp"
#include "pins.hpp"
#include "lsens.hpp"
#include "pid_controller.hpp"
#include <cmath>
// #include "printy.hpp"
// #include "C12832.h"
#include <string.h>
#include <stdlib.h>
#include <cstdarg>
#include <rtos.h>

#define SLEEP(x) (ThisThread::sleep_for(std::chrono::milliseconds(x)))

volatile enum {
  IDLE, TASK1, TASK3
} task;

// Printy printy;

// Hardware object definitions
DigitalOut mdb_enable(MDB_ENABLE);
AnalogIn potL(POT_LIN); 
AnalogIn potR(POT_RIN);

// LCD Initialization
// C12832 lcd(LCD_PINS[0], LCD_PINS[1], LCD_PINS[2], LCD_PINS[3], LCD_PINS[4]);

InterruptIn jsfire(JS_FIRE);
//InterruptIn js_up(JS_UP);
DigitalOut board_led(LED1);

// Set the motor PWM period to 50us (20 kHz)
const int MTR_PRD_US = 50;

Motor motor1(M1_DIROUT, BIPOLAR1, M1_PWMOUT, MTR_PRD_US, M1_CHB, M1_CHA, M1_FWD, M1_BACK);
Motor motor2(M2_DIROUT, BIPOLAR2, M2_PWMOUT, MTR_PRD_US, M2_CHB, M2_CHA, M2_FWD, M2_BACK);

BufferedSerial pc(USBTX, USBRX, 115200);
BufferedSerial bt(BT_TX, BT_RX, 9600);
DigitalOut status_led(BT_STATUS_LED); 

// Line Sensor Instantiation
lsens lsensor(LS1, LS2, LS3, LS4, LS5, LS6, SENS_EN[0], SENS_EN[1], SENS_EN[2]);

// Global Variables Correction
volatile bool printed = false;    // Add volatile to prevent state desynchronization caused by compiler optimization
const float MAX_SPEED = 1.2f;     // Maximum speed based on real physical limits to prevent severe PID over-saturation

// Ensure PID instances are declared before the interrupt function so they can be called within it
PIDController m1_pid(0.6f, 5.0f, 0.0f, 0.0f, 1.0f);
PIDController m2_pid(0.6f, 5.0f, 0.0f, 0.0f, 1.0f);

// int lcd_counter = 0;
bool last_led_state = false;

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

/**
 * Unified BLE reception layer (non-blocking)
 * Solves data loss issues caused by dual-parser serial port preemption
 */
void process_ble() {
    static char rx_buffer[64];
    static int rx_idx = 0;
    
    while (bt.readable()) {
        char c;
        bt.read(&c, 1);
        
        // If carriage return or line feed is received, it means a message is finished, start parsing
        if (c == '\n' || c == '\r') {
            if (rx_idx > 0) {
                rx_buffer[rx_idx] = '\0'; // Add null terminator
                
                // 1. Parse PID tuning commands (format P:0.8)
                if (rx_buffer[0] == 'P' || rx_buffer[0] == 'I' || rx_buffer[0] == 'D') {
                    if (rx_buffer[1] == ':') {
                        float val = atof(&rx_buffer[2]);
                        // Validity check: not NaN and within reasonable range
                        if (std::isfinite(val) && val >= 0.0f && val < 50.0f) {
                            if (rx_buffer[0] == 'P') { 
                                m1_pid.set_kp(val); m2_pid.set_kp(val); 
                                dual_printf("\r\n[BLE] KP Update: %.2f\n", val);
                            } else if (rx_buffer[0] == 'I') { 
                                m1_pid.set_ki(val); m2_pid.set_ki(val); 
                                dual_printf("\r\n[BLE] KI Update: %.2f\n", val);
                            } else if (rx_buffer[0] == 'D') { 
                                m1_pid.set_kd(val); m2_pid.set_kd(val); 
                                dual_printf("\r\n[BLE] KD Update: %.2f\n", val);
                            }
                        } else {
                            dual_printf("\r\n[BLE] Error: Invalid PID value!\n");
                        }
                    }
                } 
                // 2. Parse LED control commands (format LED:1)
                else if (strncmp(rx_buffer, "LED:", 4) == 0) {
                    int led_state = atoi(&rx_buffer[4]);
                    status_led = (led_state > 0) ? 1 : 0;
                    dual_printf("\r\n[BLE] LED Update: %d\n", status_led.read());
                }
                
                rx_idx = 0; // Parsing complete, clear index to prepare for the next message
            }
        } else if (rx_idx < sizeof(rx_buffer) - 1) {
            rx_buffer[rx_idx++] = c; // Carriage return not received, continue filling the array
        }
    }
}


void setup_bluetooth_name() {
    bt.write("AT+NAMEGroup11", 14);
    ThisThread::sleep_for(500ms);
}

// --- Task Switching Interrupt Function Correction ---
void toggle_state(void) {
    printed = false;
    
    // [Fix 2.2] Force clear integral each time a task is switched to prevent the motor from running wildly due to leftover integral terms from the previous run
    m1_pid.reset();
    m2_pid.reset();

    if (task == IDLE) {
        task = TASK1;
    } else if (task == TASK1) {
        task = TASK3;
    } else {
        task = IDLE;
    }
}

void toggle_dir(void) {
  motor1.toggle_dir();
  motor2.toggle_dir();
  return;
}

int main() {
  float sens_read[6] = {0}; 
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
  jsfire.rise(&toggle_state);
  
  // [Fix 1.2] Declare and start Timer outside the main loop
  static Timer loop_timer;
  loop_timer.start();

  while(1) {
    // [Fix 1.1] Call the unified Bluetooth parser once per loop
    process_ble();

    switch (task) {
      case IDLE:
        if (!printed) {
          dual_printf("\r\n\n=== System IDLE ===\n");
          printed = true;
          last_led_state = !status_led; 
        }
        
        motor1.set_pwm_command(0.0f);
        motor2.set_pwm_command(0.0f);
        
        // Update display only when hardware state changes
        if (last_led_state != status_led) {
            // INVERTED Logic: Show OFF when LED is ON (1), and ON when LED is OFF (0)
            dual_printf("\rLED Status: %s ", (status_led ? "OFF" : "ON ")); 
            last_led_state = status_led;
        }
        ThisThread::sleep_for(50ms);
      break;

      case TASK1: {
        if (!printed) {
          dual_printf("\r\n\nTask 1: True-DT PID Speed Control\n");
          printed = true;
        }
        
        // [Fix 1.2] Calculate the real dt for this round (including printing and execution time)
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

      case TASK3: {
        if (!printed) {
          dual_printf("\r\n\nTask 3: Sensor Read\n");
          printed = true;
        }
        
        lsensor.read_all(sens_read, 0); 
        dual_printf("\rSensors: %.2f, %.2f, %.2f, %.2f, %.2f, %.2f", sens_read[0], sens_read[1], sens_read[2], sens_read[3], sens_read[4], sens_read[5]);
        ThisThread::sleep_for(500ms);
      }
      break;

      default:
      break;
    }
  }
  return 0;
}