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
      printy << "\rRunning...\n";
        // PWM speed test
        // MAKE SURE THE BUGGY IS UPSIDE DOWN OR OTHERWISE SAFE TO MOVE ABOUT
        // ELSE IT MIGHT RUN OFF AND GET DAMAGED
      /* 

      for (float i = 1; i <= 100.0f; i += 1.0f) {
          motor1.set_speed(1.0f / i);
           
          ThisThread::sleep_for(100ms);
          if (0 == motor1.get_speed()) {
             printy << "\r" << Printy::setprecision(3) << i << "\% Motor 1: Duty Cycle Insufficient\n";
          } else ThisThread::sleep_for(1s);
        }
        motor1.stop();
      
        for (float i = 1; i <= 100.0f; i += 1.0f) {
          motor2.set_speed(1.0f / i);
          if (0 == motor2.get_speed()) {
             printy << "\r" << Printy::setprecision(3) << i << "\% Motor 2: Duty Cycle Insufficient\n";
          } else ThisThread::sleep_for(1s); 
        }
        motor2.stop();

        fflush(NULL);
        */
      ThisThread::sleep_for(1s);
    }
}
