#include "mbed.h"
#include "motor.hpp"
#include "pins.hpp"
#include "rgb_led.hpp"
#include "printy.hpp"

Printy printy;

int main() {
    Motor motor1(M1_DIROUT, BIPOLAR1, M1_PWMOUT, MTR_PRD_US, M1_CHA, M1_CHB);
    Motor motor2(M2_DIROUT, BIPOLAR2, M2_PWMOUT, MTR_PRD_US, M2_CHA, M2_CHB);
    DigitalOut mdb_enable(MDB_ENABLE);
    mdb_enable = 0;
    motor2.set_dir(1);
    motor1.set_dir(1);
    motor1.pwm.write(0.1f);
    motor2.pwm.write(0.7f);
    while(1) {
    }
}
