#include "mbed.h"
#include "motor.hpp"
#include "pins.hpp"
#include "rgb_led.hpp"
#include "printy.hpp"
#include "C12832.h"

Printy printy;
DigitalOut mdb_enable(MDB_ENABLE);
AnalogIn potL(PA_0); 
AnalogIn potR(PA_1);
C12832 lcd(LCD_PINS[0], LCD_PINS[1], LCD_PINS[2], LCD_PINS[3], LCD_PINS[4]);

#define SLEEP(x) (ThisThread::sleep_for((x)))

int main() {
  mdb_enable = 1;
  Motor motor1(M1_DIROUT, BIPOLAR1, M1_PWMOUT, MTR_PRD_US, M1_CHA, M1_CHB);
  Motor motor2(M2_DIROUT, BIPOLAR2, M2_PWMOUT, MTR_PRD_US, M2_CHA, M2_CHB);

  while(1) {
    motor1.set_speed(potL.read());
    motor2.set_speed(potR.read());
    printf("\rSpeed1: %.2f, Speed2: %.2f", motor1.get_speed(), motor2.get_speed());
    ThisThread::sleep_for(10ms);
  }
}
