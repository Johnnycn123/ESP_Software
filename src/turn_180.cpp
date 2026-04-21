#include "turn_180.hpp"

#include <cstdlib>

Turn180Controller::Turn180Controller(Motor& m1, Motor& m2, PIDController& line_pid, PIDController& m1_pid,
                                     PIDController& m2_pid, volatile bool& race_turn_req) noexcept
    : m1_(m1), m2_(m2), line_pid_(line_pid), m1_pid_(m1_pid), m2_pid_(m2_pid), race_turn_req_(race_turn_req) {}

void Turn180Controller::reset() noexcept {
  phase_ = Phase::Idle;
  phase_t_ = 0.0f;
  tick_ = 0;
}

bool Turn180Controller::step_while_racing(float actual_dt) noexcept {
  const int tgt = TURN_180_TARGET_PULSES;

  if (race_turn_req_ && phase_ == Phase::Idle) {
    phase_ = Phase::PreHold;
    phase_t_ = 0.0f;
    tick_ = 0;
    start_p1_ = m1_.get_raw_pulses();
    start_p2_ = m2_.get_raw_pulses();
    halt_pids();
    race_turn_req_ = false;
  }

  switch (phase_) {
    case Phase::Idle:
      return false;

    case Phase::PreHold:
      phase_t_ += actual_dt;
      motors_zero();
      if (phase_t_ >= kCalmS) {
        phase_ = Phase::Turn;
        phase_t_ = 0.0f;
        tick_ = 0;
        start_p1_ = m1_.get_raw_pulses();
        start_p2_ = m2_.get_raw_pulses();
      }
      return true;

    case Phase::Turn: {
      phase_t_ += actual_dt;
      const int d1 = std::abs(m1_.get_raw_pulses() - start_p1_);
      const int d2 = std::abs(m2_.get_raw_pulses() - start_p2_);
      const int d_avg = (d1 + d2) / 2;
      m1_.set_pwm_command(-kPwmCmd);
      m2_.set_pwm_command(kPwmCmd);
      if (d_avg >= tgt || phase_t_ >= kTimeoutS) {
        motors_zero();
        halt_pids();
        phase_ = Phase::PostTurnCalm;
        phase_t_ = 0.0f;
        tick_ = 0;
      }
      return true;
    }

    case Phase::PostTurnCalm:
      phase_t_ += actual_dt;
      motors_zero();
      if (phase_t_ >= kCalmS) {
        phase_ = Phase::Idle;
        halt_pids();
      }
      return true;
  }
  return false;
}
