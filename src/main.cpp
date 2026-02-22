#include "mbed.h"
#include "motor.hpp"
#include "pins.hpp"
#include "rgb_led.hpp"
#include "printy.hpp"

Printy printy;
DigitalOut mdb_enable(MDB_ENABLE);
    
int main() {
    mdb_enable = 1;
    Motor motor1(M1_DIROUT, BIPOLAR1, M1_PWMOUT, MTR_PRD_US, M1_CHA, M1_CHB);
    Motor motor2(M2_DIROUT, BIPOLAR2, M2_PWMOUT, MTR_PRD_US, M2_CHA, M2_CHB);

    int dir = 0;
    while(1) {
        motor1.set_dir(dir);
        dir = (dir == 0) ? 1 : 0;
        motor2.set_dir(dir);
        ThisThread::sleep_for(1s);
    }
}
