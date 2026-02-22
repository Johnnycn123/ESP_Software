#include "mbed.h"
#include "motor.hpp"
#include "pins.hpp"
#include "rgb_led.hpp"
#include "printy.hpp"
#include "potentiometer.hpp"

Printy printy;
DigitalOut mdb_enable(MDB_ENABLE);
   
#define SLEEP(x) (ThisThread::sleep_for((x)))

int main() {
    mdb_enable = 1;
    Motor motor1(M1_DIROUT, BIPOLAR1, M1_PWMOUT, MTR_PRD_US, M1_CHA, M1_CHB);
    Motor motor2(M2_DIROUT, BIPOLAR2, M2_PWMOUT, MTR_PRD_US, M2_CHA, M2_CHB);
    // motor1.set_speed(0.5f);
    // motor2.set_speed(0.5f);

    int dir = 0;

    SamplingPotentiometer p_left(A0, 3.3f, 100.0f), p_right(A1, 3.3f, 100.0f);

    while(1) {
        printf("%f, %f", p_left.getCurrentSampleVolts(), p_right.getCurrentSampleVolts())
        // printf("\rMotor1 Speed: %.2f | Motor2 Speed: %.2f", motor1.get_speed(), motor2.get_speed());  
        fflush(NULL);
        ThisThread::sleep_for(500ms);
    }
}
