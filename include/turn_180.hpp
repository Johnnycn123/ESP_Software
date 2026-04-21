#ifndef TURN_180_HPP
#define TURN_180_HPP

#include "motor.hpp"
#include "pid_controller.hpp"
#include <cstdint>

class Turn180Controller {
public:
  Turn180Controller(Motor& m1, Motor& m2, PIDController& line_pid, PIDController& m1_pid, PIDController& m2_pid,
                    volatile bool& race_turn_req) noexcept;

  void reset() noexcept;
  bool step_while_racing(float actual_dt) noexcept;
  bool busy() const noexcept { return phase_ != Phase::Idle; }

private:
  enum class Phase : uint8_t { Idle, PreHold, Turn, PostTurnCalm };

  void halt_pids() noexcept {
    line_pid_.reset();
    m1_pid_.reset();
    m2_pid_.reset();
  }
  void motors_zero() noexcept {
    m1_.set_pwm_command(0.0f);
    m2_.set_pwm_command(0.0f);
  }

  Motor& m1_;
  Motor& m2_;
  PIDController& line_pid_;
  PIDController& m1_pid_;
  PIDController& m2_pid_;
  volatile bool& race_turn_req_;

  Phase phase_{Phase::Idle};
  float phase_t_{0.0f};
  int start_p1_{0};
  int start_p2_{0};
  int tick_{0};

  static constexpr float kPwmCmd = 0.24f;
  static constexpr float kTimeoutS = 4.0f;
  static constexpr float kCalmS = 0.5f;
  static constexpr int kPrintEvery = 5;
};

#endif
