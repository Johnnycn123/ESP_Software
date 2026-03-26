#include "motor.hpp"
#include "QEI.h"
#include "mbed.h"
#include <chrono>

Motor::Motor(PinName dirPin, PinName bip, PinName pwmPin, int prd_us, PinName chA, PinName chB) noexcept
    : duty_cycle(0), pulse_count(0), 
      period(prd_us), dirOut(dirPin), bipolar(bip),
      pwm(pwmPin), quad(chA, chB, NC, 256),
      target_speed(0.0f), integral_error(0.0f), Kp(0.5f), Ki(5.0f) // <-- Initialize PID variables with conservative starting values
{
        pwm.period_us(prd_us);
        pwm.write(1.0f); // The motor drive board speed is controlled by (100% - dutyCycle)
                         // Higher the PWM write value, lower the actual speed
        pulse_sampler.attach(callback(this, &Motor::calc_speed),
        std::chrono::microseconds(TICKER_PERIOD_US));
        bipolar = 0;
        dirOut = 0;
}

void Motor::calc_speed(void) noexcept {
  // Calculate current real speed
  int current_pulses = quad.getPulses();
  int dPulses = current_pulses - pulse_count;
  
  // Calculate sampling time dt in seconds
  const float dt = static_cast<float>(TICKER_PERIOD_US) * 1e-6f;
  const float pulses_per_second = static_cast<float>(dPulses) / dt;
  
  current_speed = (pulses_per_second / 256.0f) * 3.1415f * 2.0f * WHEEL_RAD;
  pulse_count = current_pulses;

  // Use absolute speed for the PI controller (assuming unidirectional cruise control)
  float abs_current_speed = current_speed < 0 ? -current_speed : current_speed;

  // Core PI Control Logic
  
  // Calculate error: Target speed minus actual speed
  float error = target_speed - abs_current_speed;

  // Accumulate error (Integral term: overcomes constant friction like holding the wheel or climbing a ramp)
  integral_error += error * dt;

  // [CRITICAL SAFETY PATCH]: Anti-windup (Integral limiting)
  // Prevents the integral term from growing infinitely when the motor is stalled or held by hand.
  float max_integral = 1.0f / Ki; 
  if (integral_error > max_integral) integral_error = max_integral;
  if (integral_error < -max_integral) integral_error = -max_integral;

  // Calculate the control output (Required power from 0.0 to 1.0)
  float control_output = (Kp * error) + (Ki * integral_error);

  // Clamp the output to ensure it stays strictly within 0.0 (0%) and 1.0 (100%)
  if (control_output > 1.0f) control_output = 1.0f;
  if (control_output < 0.0f) control_output = 0.0f;

  // If the target speed is roughly 0, force cut the power and clear the integral to prevent stationary jitter
  if (target_speed <= 0.01f) {
      control_output = 0.0f;
      integral_error = 0.0f;
  }

  // Drive the motor (Accounting for inverted hardware logic)
  // When control_output is 1.0 (full load), we write 0.0 to the PWM
  // When control_output is 0.0 (empty), we write 1.0 to the PWM
  pwm.write(1.0f - control_output); 
}

void Motor::stop() noexcept {
  set_speed(0.0f);
  integral_error = 0.0f; // Clear integral error on stop to prevent sudden jumps on the next start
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
  // The input 'speed' is no longer a 0~1 duty cycle, but the target physical speed in m/s
  target_speed = speed; 
}

float Motor::get_speed(void) const noexcept { return current_speed; }

void Motor::toggle_dir(void) {
  int dir = (int)dirOut.read();
  dir ^= 1U;
  dirOut.write(dir);
  return;
}