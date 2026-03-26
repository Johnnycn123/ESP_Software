#include "mbed.h"
#include "motor.hpp"
#include "printy.hpp"
#include "pins.hpp"
// #include "C12832.h"
#include "bluetooth.hpp" 
#include "lsens.hpp"
#include <string.h>
#include <stdlib.h>

#define SLEEP(x) (ThisThread::sleep_for(std::chrono::milliseconds(x)))

volatile enum {
  IDLE, TASK1, TASK2, TASK3, TASK_BLE
} task;

Printy printy;

// Hardware object definitions
DigitalOut mdb_enable(MDB_ENABLE);
AnalogIn potL(POT_LIN); 
AnalogIn potR(POT_RIN);

// LCD Initialization
// C12832 lcd(LCD_PINS[0], LCD_PINS[1], LCD_PINS[2], LCD_PINS[3], LCD_PINS[4]);

InterruptIn jsfire(JS_FIRE);
//InterruptIn js_up(JS_UP);
DigitalOut board_led(LED1);

Motor motor1(M1_DIROUT, BIPOLAR1, M1_PWMOUT, MTR_PRD_US, M1_CHB, M1_CHA);
Motor motor2(M2_DIROUT, BIPOLAR2, M2_PWMOUT, MTR_PRD_US, M2_CHB, M2_CHA);

BufferedSerial pc(USBTX, USBRX, 115200);
BufferedSerial bt(BT_TX, BT_RX, 9600);
DigitalOut status_led(BT_STATUS_LED); 

// Line Sensor Instantiation
lsens lsensor(LS1, LS2, LS3, LS4, LS5, LS6, SENS_EN[0], SENS_EN[1], SENS_EN[2]);

bool printed = false;
// int lcd_counter = 0;
bool last_led_state = false; 

// Set the Bluetooth broadcast name to "Group11"
void setup_bluetooth_name() {
    bt.write("AT+NAMEGroup11", 14);
    ThisThread::sleep_for(500ms);
}

/* Drive robot in a square pattern
static void do_square(void) {
  motors_low; gohalfm(500);
  motors_low; turn_clkw(490);
  motors_low; gohalfm(500);
  motors_low; turn_clkw(520);
  motors_low; gohalfm(500);
  motors_low; turn_clkw(520);
  motors_low; gohalfm(520);
  motors_low; turn_180(480);
  motors_low;
}
*/

void toggle_state(void) {
  printed = false;
  switch (task) {
    case IDLE:
      task = TASK1;
    break;

    case TASK1:
      task = TASK2;
    break;

    case TASK2:
      task = TASK3;
    break;

    case TASK3:
      task = TASK_BLE;
    break;

    case TASK_BLE: 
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

  // Give hardware time to settle
  ThisThread::sleep_for(200ms);
  // lcd.cls();
  // lcd.locate(0,0);
  // lcd.printf("Initializing...");

  // Initial hardware states
  task = IDLE;
  mdb_enable = 1; 
  status_led = 0;
  motor1.set_dir(M1_FWD);
  motor2.set_dir(M2_FWD);
  motors_low;
  lsensor.enable(0);


  // Bluetooth configuration
  bt.set_blocking(false);
  setup_bluetooth_name();

  // Set up interrupts
  jsfire.rise(&toggle_state);
  
  // lcd.cls();
  while(1) {
    // always poll the BLE module and update the status LED (inverted)
    handle_ble_task(bt, status_led, true);

    switch (task) {
      case IDLE:
        if (!printed) {
          printf("\r\n\nIDLE: group11\n");
          motor1.set_speed(0.0f);
          motor2.set_speed(0.0f);
          printed = true;
          last_led_state = !status_led; 
        }
        
        // Update display only when hardware state changes
        if (last_led_state != status_led) {
            // INVERTED Logic: Show OFF when LED is ON (1), and ON when LED is OFF (0)
            printf("\rLED Status: %s ", (status_led ? "OFF" : "ON ")); 
            last_led_state = status_led;
        }
        ThisThread::sleep_for(50ms);
      break;

      case TASK1: {
        if (!printed) {
          printf("\r\n\nTask 1: PI Speed Control Demo\n");
          // lcd.cls();
          // lcd.locate(0,0);
          // lcd.printf("Task 1: PI Control");
          printed = true;
        }
        
        //Define the buggy's maximum physical speed (m/s)
        //based on previous no-load tests(4.5) CHANGE THE VALUE IF NEEDED!!!
        const float MAX_SPEED = 4.5f; 

        //Compensate for the faulty M1 potentiometer (multiply by 2.0 and cap at 1.0)
        float pot_left_val = potL.read() * 2.0f;
        if (pot_left_val > 1.0f) pot_left_val = 1.0f; 
        
        //M2 potentiometer is fully functional, read normally
        float pot_right_val = potR.read(); 

        //Map readings to target physical speed
        //Convert the 0.0~1.0 potentiometer percentage to 0.0~4.5 m/s physical speed
        float target_m1 = pot_left_val * MAX_SPEED;
        float target_m2 = pot_right_val * MAX_SPEED;

        //Send target speeds to the motors' PI controllers
        motor1.set_speed(target_m1);
        motor2.set_speed(target_m2);
        
        //Get real speed
        float real_m1 = motor1.get_speed();
        float real_m2 = motor2.get_speed();

        //Print telemetry data
        //Print format: Tgt(Target Speed) | Real(Actual Speed)
        printf("\rTgt(L:%.2f R:%.2f) | Real(M1:%.2f M2:%.2f)   ", 
               target_m1, target_m2, real_m1, real_m2);
        
               
        /*display actual speeds on the LCD
        lcd.locate(0, 10);
        lcd.printf("M1:%.2f M2:%.2f", real_m1, real_m2);
        */

        ThisThread::sleep_for(50ms);
      }
      break;

      case TASK2:
        if (!printed) {
          printf("\r\n\nTask 2: Square Run\n");
          printed = true;
        }
        //do_square();
        //task = IDLE;
      break;

      case TASK3: {
        if (!printed) {
          printf("\r\n\nTask 3: Sensor Read\n");
          printed = true;
        }
        
        lsensor.read_all(sens_read, 0); 
        printf("\rSensors: %.2f, %.2f, %.2f, %.2f, %.2f, %.2f", sens_read[0], sens_read[1], sens_read[2], sens_read[3], sens_read[4], sens_read[5]);
        ThisThread::sleep_for(500ms);
      }
      break;

      // Task 6: Bluetooth Command Mode
      case TASK_BLE:
        if (!printed) {
          // lcd.cls();
          // lcd.locate(0,0);
          // lcd.printf("Task 6: BLE Mode");
          // lcd.locate(0,10);
          // lcd.printf("Waiting for phone...");
          printed = true;
        }
        // delegate BLE command handling (non‑inverted) to bluetooth.hpp
        handle_ble_task(bt, board_led); 
      break;

      default:
      break;
    }
    fflush(NULL);
  }
  return 0;
}
