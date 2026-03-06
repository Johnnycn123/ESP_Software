#include "mbed.h"
#include "motor.hpp"
#include "pins.hpp"
#include "C12832.h"
#include "bluetooth.hpp" 
#include <string.h>

#define M1_FWD 1
#define M2_FWD 1
#define SLEEP(x) (ThisThread::sleep_for(std::chrono::milliseconds(x)))

// [Updated] Added TASK_BLE to the state machine
volatile enum {
  IDLE, TASK1, TASK2, TASK_BLE
} task;

Printy printy;

// Hardware object definitions
DigitalOut mdb_enable(MDB_ENABLE);
AnalogIn potL(PA_0); 
AnalogIn potR(PA_1);

// LCD Initialization
C12832 lcd(LCD_PINS[0], LCD_PINS[1], LCD_PINS[2], LCD_PINS[3], LCD_PINS[4]);

InterruptIn jsfire(PB_5);
InterruptIn js_up(PA_4);
DigitalOut board_led(LED1); // [New] For Task 6 feedback

Motor motor1(M1_DIROUT, BIPOLAR1, M1_PWMOUT, MTR_PRD_US, M1_CHA, M1_CHB);
Motor motor2(M2_DIROUT, BIPOLAR2, M2_PWMOUT, MTR_PRD_US, M2_CHA, M2_CHB);

BufferedSerial pc(USBTX, USBRX, 115200);
BufferedSerial ble(BLE_TX, BLE_RX, 9600);
//DigitalOut status_led(D5); 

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

// [Updated] Modified toggle_state to include TASK_BLE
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
      task = TASK_BLE; // Transition to BLE [New]
    break;

    case TASK_BLE: 
      task = IDLE; // Back to IDLE
    break;
  }
}

void toggle_dir(void) {
  motor1.toggle_dir();
  motor2.toggle_dir();
  return;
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
      break;

      // [New] Task 6: Bluetooth Command Mode
      case TASK_BLE:
        if (!printed) {
          lcd.cls();
          lcd.locate(0,0);
          lcd.printf("Task 6: BLE Mode");
          lcd.locate(0,10);
          lcd.printf("Waiting for phone...");
          printed = true;
        }
        // Logic from bluetooth.hpp using BufferedSerial ble
        handle_ble_task(ble, board_led); 
      break;

      default:
      break;
    }
  }
}
