#include "mbed.h"
#include "motor.hpp"
// #include "printy.hpp"
#include "pins.hpp"
// #include "C12832.h"
#include "bluetooth.hpp" 
#include "lsens.hpp"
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

bool printed = false;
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

// Set the Bluetooth broadcast name to "Group11"
void setup_bluetooth_name() {
    bt.write("AT+NAMEGroup11", 14);
    ThisThread::sleep_for(500ms);
}

void toggle_state(void) {
  printed = false;
  switch (task) {
    case IDLE:
      task = TASK1;
    break;

    case TASK1:
      task = TASK3;
    break;

    case TASK3:
      task = IDLE;
    break;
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
  
  while(1) {

    handle_ble_task(bt, status_led, true);

    switch (task) {
      case IDLE:
        if (!printed) {
          dual_printf("\r\n\nIDLE: group11\n");
          motor1.set_pwm_command(0.0f);
          motor2.set_pwm_command(0.0f);
          printed = true;
          last_led_state = !status_led; 
        }
        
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
          dual_printf("\r\n\nTask 1: Direct PWM Control (Motor HAL)\n");
          printed = true;
        }
        
        // Update motor speed readings from encoders
        // MUST be called at fixed frequency (50ms) to maintain accurate speed measurement
        motor1.update_speed(0.050f);
        motor2.update_speed(0.050f);
        
        // Read potentiometers and remap to PWM command range [-1.0, 1.0]
        // Potentiometer range: [0.0, 1.0] → we remap to [-1.0, 1.0]
        float pot_left_val = potL.read() * 2.0f - 1.0f;   // Remap [0, 1] → [-1, 1]
        float pot_right_val = potR.read() * 2.0f - 1.0f;
        
        // Clamp to valid PWM range
        if (pot_left_val > 1.0f) pot_left_val = 1.0f;
        if (pot_left_val < -1.0f) pot_left_val = -1.0f;
        if (pot_right_val > 1.0f) pot_right_val = 1.0f;
        if (pot_right_val < -1.0f) pot_right_val = -1.0f;

        // Send PWM commands to motors ([-1.0, 1.0] normalized control)
        // Positive = forward, Negative = backward
        motor1.set_pwm_command(pot_left_val);
        motor2.set_pwm_command(pot_right_val);
        
        // Get actual wheel speeds (in m/s, with sign preserved)
        float real_m1 = motor1.get_speed_mps();
        float real_m2 = motor2.get_speed_mps();

        // Decimated printing: Print once every 10 loops (500ms) to maintain 50ms control precision
        static int print_counter = 0;
        if (++print_counter >= 10) {
          print_counter = 0;
          // Print telemetry data: PWM commands and actual measured speeds
          dual_printf("\rPWM(L:%.2f R:%.2f) | Speed(M1:%.2f M2:%.2f m/s)   ", 
                 pot_left_val, pot_right_val, real_m1, real_m2);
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
    fflush(NULL);
  }
  return 0;
}