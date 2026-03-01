#include "mbed.h"
#include "motor.hpp"
#include "pins.hpp"
#include "rgb_led.hpp"
#include "printy.hpp"
#include "C12832.h"
#include "bluetooth.hpp" // [New] Include BLE header


#define SLEEP(x) (ThisThread::sleep_for((x)))

// [Updated] Added TASK_BLE to the state machine
volatile enum {
  IDLE, TASK1, TASK2, TASK_BLE
} task;

Printy printy;

DigitalOut mdb_enable(MDB_ENABLE);

AnalogIn potL(PA_0); 
AnalogIn potR(PA_1);
C12832 lcd(LCD_PINS[0], LCD_PINS[1], LCD_PINS[2], LCD_PINS[3], LCD_PINS[4]);
InterruptIn jsfire(PB_5);
InterruptIn js_up(PA_4);
DigitalOut board_led(LED1); // [New] For Task 6 feedback


Motor motor1(M1_DIROUT, BIPOLAR1, M1_PWMOUT, MTR_PRD_US, M1_CHA, M1_CHB);
Motor motor2(M2_DIROUT, BIPOLAR2, M2_PWMOUT, MTR_PRD_US, M2_CHA, M2_CHB);

BufferedSerial pc(USBTX, USBRX, 115200);
// [New] BLE Serial at 9600 baud
// PA_11 = TX, PA_12 = RX
BufferedSerial ble(PA_11, PA_12, 9600);

bool printed = false;

// motor1 seems stronger than motor2
// needs to be investigated
static void do_square(void) {
  // first square
  motors_low;
  printf("\rGo 50 cm\n");
  gohalfm(500ms);
  motors_low;
  printf("\rTurn Right\n");
  turn_clkw(490ms);
  motors_low;
  printf("\rGo 50 cm\n");
  gohalfm(500ms);
  motors_low;
  printf("\rTurn Right\n");
  turn_clkw(520ms);
  motors_low;
  printf("\rGo 50 cm\n");
  gohalfm(500ms);
  motors_low;
  printf("\rTurn Right\n");
  turn_clkw(520ms);
  motors_low;
  printf("\rGo 50 cm\n");
  gohalfm(520ms);
  motors_low;
  
  // turn around
  turn_180(480ms);
  motors_low;
  
  // second circle going back
  printf("\rGo 50 cm\n");
  gohalfm(300ms);
  motors_low;
  printf("\rTurn Left\n");
  turn_aclkw(200ms);
  motors_low;
  printf("\rGo 50 cm\n");
  gohalfm(500ms);
  motors_low;
  printf("\rTurn Left\n");
  turn_aclkw(400ms);
  motors_low;
  printf("\rGo 50 cm\n");
  gohalfm(500ms);
  motors_low;
  printf("\rTurn Left\n");
  turn_aclkw(400ms);
  motors_low;
  printf("\rGo 50 cm\n");
  gohalfm(500ms);
  motors_low;
  return;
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
  task = IDLE;
  motors_low;
  motor1.set_dir(M1_FWD);
  motor2.set_dir(M2_FWD);

  mdb_enable = 1;
  jsfire.rise(&toggle_state);
  js_up.rise(&toggle_dir);
  lcd.cls();

  while(1) {
    switch (task) {
      case IDLE:
          if (!printed) {
          lcd.cls();
          lcd.locate(0,0);
          lcd.printf("IDLE STATE\n");
          printed = true;
        }
      break;

      case TASK1:
        if (!printed) {
          lcd.cls();
          lcd.locate(0,0);
          lcd.printf("Task 1");
          printed = true;
        }

        lcd.cls();
        motor1.set_speed(potL.read());
        motor2.set_speed(potR.read());
        printf("\rM1 Ang. Velocity: %.2f | M2 Ang. Velocity: %.2f", motor1.get_speed(), motor2.get_speed());
        fflush(NULL);
        ThisThread::sleep_for(100ms);
      break;

      case TASK2:
        if (!printed) {
          lcd.cls();
          lcd.locate(0,0);
          lcd.printf("Task 2");
          printed = true;
        }

        lcd.cls();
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
        handle_ble_command(ble, board_led, lcd); 
      break;

      default:
      break;
    }
  }
}
