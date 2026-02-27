#include "motor.hpp"
#include "QEI.h"
#include "mbed.h"
#include <chrono>


#define M1_BACK 1
#define M1_FWD 0
#define M2_BACK 0
#define M2_FWD 1


Motor::Motor(PinName dirPin, PinName bip, PinName pwmPin, int prd_us, PinName chA, PinName chB) noexcept
    : duty_cycle(0), pulse_count(0), 
      period(prd_us), dirOut(dirPin), bipolar(bip),
      pwm(pwmPin), quad(chA, chB, NC, 256) {
        pwm.period_us(prd_us);
        pwm.write(1.0f); // the motor drive board speed is controlled by 100% - dutyCycle
                         // higher the PWM, lower the speed
        pulse_sampler.attach(callback(this, &Motor::calc_speed),
        std::chrono::microseconds(TICKER_PERIOD_US));
        bipolar = 0;
        dirOut = 0;
}

void Motor::calc_speed(void) noexcept {
  int current_pulses = quad.getPulses();
  int dPulses = current_pulses - pulse_count;
  const float pulses_per_second = static_cast<float>(dPulses) /
                                  (static_cast<float>(TICKER_PERIOD_US) * 1e-6);
  current_speed = (pulses_per_second / 256.0f) * 3.1415f * 2.0f * 0.036;
  pulse_count = current_pulses;
}

void Motor::stop() noexcept {
  set_speed(0.0f);
  return;
}

void Motor::suspend() noexcept {
  pwm.suspend();
  return;
}

void Motor::resume() noexcept {
  pwm.resume();
  return;
}

void Motor::set_dir(int newD) noexcept {
  dirOut = newD & 0x01;
  return;
}

float Motor::read_pwm() noexcept {
  return pwm.read();
}

int Motor::get_dir(void) const noexcept {
  return const_cast<DigitalOut &>(dirOut).read();
}

void Motor::set_speed(float speed) noexcept {
    pwm.write(1.0f - speed); 
    return;
}

float Motor::get_speed(void) const noexcept { return current_speed; }

void Motor::toggle_dir(void) {
    int dir = (int)dirOut.read();
    dir ^= 1U;
    dirOut.write(dir);
    return;
}
