#include "mbed.h"
#include "motor.hpp"
#include "pins.hpp"
#include "rgb_led.hpp"
#include "printy.hpp"
#include "C12832.h"


enum {
  TASK1, TASK2, TASK3, TASK4
} states;


Printy printy;
DigitalOut mdb_enable(MDB_ENABLE);
AnalogIn potL(PA_0); 
AnalogIn potR(PA_1);
C12832 lcd(LCD_PINS[0], LCD_PINS[1], LCD_PINS[2], LCD_PINS[3], LCD_PINS[4]);
DigitalIn jsfire(D4), jsleft(A4), jsright(A5);
Motor motor1(M1_DIROUT, BIPOLAR1, M1_PWMOUT, MTR_PRD_US, M1_CHA, M1_CHB);
Motor motor2(M2_DIROUT, BIPOLAR2, M2_PWMOUT, MTR_PRD_US, M2_CHA, M2_CHB);

#define SLEEP(x) (ThisThread::sleep_for((x)))

static int m1_dir = 0;
static int m2_dir = 0;

BufferedSerial pc(USBTX, USBRX, 115200);



static void fnup(void) {
  m1_dir ^= 1;
  motor1.set_dir(m1_dir);
}


static void poll_events(void) {
  if (1 == jsleft.read()) {
    motor1.set_dir(1);
  } else {
    motor1.set_dir(0);
  }
  if (1 == jsfire.read()) {
    motor2.set_dir(1);
  } else {
    motor2.set_dir(0);
  }
}

#define motors_low \
  motor1.set_speed(0.0f);\
  motor2.set_speed(0.0f);\
  SLEEP(500ms);\

#define turn_aclkw(span) \
  motor1.set_speed(0.6f);\
  motor2.set_speed(0.0f);\
  SLEEP((span));\

#define turn_clkw(span) \
  motor1.set_speed(0.0f);\
  motor2.set_speed(0.6f);\
  SLEEP((span));\

#define gohalfm(span)\
  motor1.set_speed(0.6f);\
  motor2.set_speed(0.6f);\
  SLEEP((span));\

#define turn_180(span)\
  motor1.set_dir(1);\
  SLEEP(100ms);\
  motor1.set_speed(0.6f);\
  motor2.set_speed(0.6f);\
  SLEEP((span));\
  motor1.set_dir(0);\


static void do_square(void) {
  motors_low;
  gohalfm(500ms);
  motors_low;
  turn_clkw(450ms);
  motors_low;
  gohalfm(500ms);
  motors_low;
  turn_clkw(520ms);
  motors_low;
  gohalfm(500ms);
  motors_low;
  turn_clkw(450ms);
  motors_low;
  gohalfm(500ms);
  motors_low;
  turn_180(400ms);
  motors_low;
  gohalfm(500ms);
  motors_low;
  turn_aclkw(300ms);
  motors_low;
  gohalfm(500ms);
  motors_low;
  turn_aclkw(400ms);
  motors_low;
  gohalfm(500ms);
  motors_low;
  turn_aclkw(300ms);
  motors_low;
  gohalfm(500ms);
  motors_low;
  return;
}


//Fixes
//
//BIPOLAR OF MOTOR 2 IS FUCKED
//it goes backwards when not connected to the stm32 directlt (jp5 is swapped)
//using set_dir has no effect likely a hardware issue
//do the speed and pulses thingy should be easy

int main() {
 // up.rise(&fnup);
  //motor1.set_dir(m1_dir);
  //motor2.set_dir(m2_dir);
  mdb_enable = 1;
  do_square();
  while(1) {
    lcd.cls();
    motor1.set_speed(potL.read());
    motor2.set_speed(potR.read());
    lcd.locate(0,0);
    lcd.printf("%f", potR.read());
    poll_events();
    ThisThread::sleep_for(1s);
  }
}














