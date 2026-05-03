#include "motor.hpp"
#include <algorithm>

Motor::Motor(PinName dir_pin, PinName bip_pin, PinName pwm_pin,
             int period_us, PinName enc_cha, PinName enc_chb,
             int fwd_dir, int bwd_dir) noexcept
    : dir_pin_(dir_pin),
      bipolar_pin_(bip_pin),
      pwm_(pwm_pin),
      encoder_(enc_cha, enc_chb, NC, ENCODER_PPR),
      previous_pulses_(0),
      current_speed_mps_(0.0f),
      speed_history_index_(0),
      speed_history_count_(0),
      speed_window_pulses_(0),
      speed_window_dt_(0.0f),
      forward_dir_(fwd_dir & 0x01),
      backward_dir_(bwd_dir & 0x01) {
  // Initialize PWM
  pwm_.period_us(period_us);
  pwm_.write(1.0f);  // Start with motor disabled (inverted logic)

  // Initialize GPIO
  bipolar_pin_ = 0;
  dir_pin_ = 0;

  // Initialize encoder
  encoder_.reset();
  speed_delta_history_.fill(0);
  speed_dt_history_.fill(0.0f);
}

void Motor::update_speed(float dt) noexcept {
  if (dt <= 0.0f) return;  // Safety check: skip invalid time deltas

  // Sample encoder every control tick, but estimate speed over a short rolling
  // window to avoid feeding 1 ms pulse quantization directly into speed PID.
  const int current_pulses = encoder_.getPulses();
  const int delta_pulses = current_pulses - previous_pulses_;
  previous_pulses_ = current_pulses;

  if (speed_history_count_ < kSpeedEstimateWindowSamples) {
    ++speed_history_count_;
  } else {
    speed_window_pulses_ -= speed_delta_history_[speed_history_index_];
    speed_window_dt_ -= speed_dt_history_[speed_history_index_];
  }

  speed_delta_history_[speed_history_index_] = delta_pulses;
  speed_dt_history_[speed_history_index_] = dt;
  speed_window_pulses_ += delta_pulses;
  speed_window_dt_ += dt;
  speed_history_index_ = (speed_history_index_ + 1) % kSpeedEstimateWindowSamples;

  if (speed_window_dt_ <= 0.0f) return;

  // Convert pulses to linear velocity
  // Linear distance per pulse: (2π × R) / PPR
  // Velocity = distance / time
  const float meter_per_pulse = (2.0f * 3.14159265359f * WHEEL_RADIUS) / static_cast<float>(ENCODER_PPR);
  current_speed_mps_ = (static_cast<float>(speed_window_pulses_) * meter_per_pulse) / speed_window_dt_;

  // Speed sign is preserved: positive = forward, negative = backward
}

void Motor::reset_speed_estimator() noexcept {
  previous_pulses_ = encoder_.getPulses();
  current_speed_mps_ = 0.0f;
  speed_delta_history_.fill(0);
  speed_dt_history_.fill(0.0f);
  speed_history_index_ = 0;
  speed_history_count_ = 0;
  speed_window_pulses_ = 0;
  speed_window_dt_ = 0.0f;
}

void Motor::set_pwm_command(float u) noexcept {
  // Clamp input to [-1.0, 1.0]
  u = std::max(-1.0f, std::min(1.0f, u));

  // Determine direction and magnitude
  if (u >= 0.0f) {
    // Forward motion - use forward_dir_ configured at construction
    set_dir(forward_dir_);
    // Hardware has inverted logic: write (1.0 - u) for u% duty cycle
    pwm_.write(1.0f - u);
  } else {
    // Reverse motion (u < 0) - use backward_dir_ configured at construction
    set_dir(backward_dir_);
    // For negative u, take absolute value and apply inverted logic
    pwm_.write(1.0f - (-u));
  }
}

void Motor::set_dir(int direction) noexcept {
  dir_pin_ = (direction & 0x01);
}

int Motor::get_dir() const noexcept {
  // Using const_cast to force the removal of missing const restrictions in the mbed library
  return static_cast<int>(const_cast<mbed::DigitalOut&>(dir_pin_).read());
}

void Motor::toggle_dir() noexcept {
  int current = get_dir();
  set_dir(current ^ 1);
}
