#include "mbed.h"
#include "motor.hpp"
#include "pins.hpp"
#include "C12832.h"
#include <string.h>

#define M1_FWD 1
#define M2_FWD 1
#define SLEEP(x) (ThisThread::sleep_for(std::chrono::milliseconds(x)))

// State machine enumeration
volatile enum { IDLE, TASK1, TASK2 } task = IDLE;

// Hardware object definitions
DigitalOut mdb_enable(MDB_ENABLE);
AnalogIn potL(PA_0); 
AnalogIn potR(PA_1);

// LCD Initialization
C12832 lcd(LCD_PINS[0], LCD_PINS[1], LCD_PINS[2], LCD_PINS[3], LCD_PINS[4]);

InterruptIn jsfire(PB_5);
InterruptIn js_up(PA_4);

Motor motor1(M1_DIROUT, BIPOLAR1, M1_PWMOUT, MTR_PRD_US, M1_CHA, M1_CHB);
Motor motor2(M2_DIROUT, BIPOLAR2, M2_PWMOUT, MTR_PRD_US, M2_CHA, M2_CHB);

// Initialize Bluetooth on UART6 (PA_11, PA_12) at 9600 baud
static BufferedSerial bt(BT_TX, BT_RX, 9600); 

// Status LED on the Application Shield (D5 is the Red LED)
DigitalOut status_led(D5); 

bool printed = false;
int lcd_counter = 0;
bool last_led_state = false; 

// Poll Bluetooth for incoming data ('1' or '0')
void check_bluetooth() {
    if (bt.readable()) {
        char c;
        if (bt.read(&c, 1) > 0) {
            if (c == '1') status_led = 0;      // Physical LED ON (i dont know why but the logic is inverted)
            else if (c == '0') status_led = 1; // Physical LED OFF
        }
    }
}

// Set the Bluetooth broadcast name to "group11"
void setup_bluetooth_name() {
    const char* name_cmd = "AT+NAMEgroup11";
    bt.write(name_cmd, strlen(name_cmd));
    ThisThread::sleep_for(500ms);
}

// Drive robot in a square pattern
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

// Interrupt handler for joystick center button
void toggle_state(void) {
  printed = false; 
  if (task == IDLE) task = TASK1;
  else if (task == TASK1) task = TASK2;
  else task = IDLE;
}

int main() {
  // Give hardware time to settle
  ThisThread::sleep_for(200ms);
  lcd.cls();
  lcd.locate(0,0);
  lcd.printf("Initializing...");

  // Bluetooth configuration
  bt.set_blocking(false);
  setup_bluetooth_name();

  // Initial hardware states
  task = IDLE;
  mdb_enable = 1; 
  status_led = 0;
  motor1.set_dir(M1_FWD);
  motor2.set_dir(M2_FWD);
  motors_low;

  // Set up interrupts
  jsfire.rise(&toggle_state);
  
  lcd.cls();
  while(1) {
    check_bluetooth();

    switch (task) {
      case IDLE:
        if (!printed) {
          lcd.cls();
          lcd.locate(0,0);
          lcd.printf("IDLE: group11");
          motor1.set_speed(0.0f);
          motor2.set_speed(0.0f);
          printed = true;
          last_led_state = !status_led; 
        }
        
        // Update display only when hardware state changes
        if (last_led_state != status_led) {
            lcd.locate(0,12);
            // INVERTED Logic: Show OFF when LED is ON (1), and ON when LED is OFF (0)
            lcd.printf("LED Status: %s ", (status_led ? "OFF" : "ON ")); 
            last_led_state = status_led;
        }
        ThisThread::sleep_for(50ms);
      break;

      case TASK1:
        if (!printed) {
          lcd.cls();
          lcd.locate(0,0);
          lcd.printf("Task 1: Pot Control");
          printed = true;
        }
        motor1.set_speed(potL.read());
        motor2.set_speed(potR.read());
        
        // Refresh display at ~2Hz
        lcd_counter++;
        if (lcd_counter >= 10) { 
            lcd_counter = 0;
            lcd.locate(0,12); 
            lcd.printf("M1:%.2f M2:%.2f  ", motor1.get_speed(), motor2.get_speed());
        }
        ThisThread::sleep_for(50ms);
      break;

      case TASK2:
        if (!printed) {
          lcd.cls();
          lcd.locate(0,0);
          lcd.printf("Task 2: Square Run");
          printed = true;
        }
        do_square();
        task = IDLE;
        printed = false; 
      break;
    }
  }
}