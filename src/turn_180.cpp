#include "turn_180.hpp"
#include "tuning_config.hpp"

#include <cstdlib>

extern void dual_printf(const char* format, ...);

Turn180Controller::Turn180Controller(Motor& m1, Motor& m2, PIDController& line_pid, PIDController& m1_pid,
                                     PIDController& m2_pid, volatile bool& race_turn_req) noexcept
    : m1_(m1), m2_(m2), line_pid_(line_pid), m1_pid_(m1_pid), m2_pid_(m2_pid), race_turn_req_(race_turn_req) {}

void Turn180Controller::reset() noexcept {
  phase_ = Phase::Idle;
  phase_t_ = 0.0f;
  completed_ = false;
}

bool Turn180Controller::step_while_racing(float actual_dt) noexcept {
  if (race_turn_req_) {
    if (phase_ == Phase::Idle) {
      motors_zero();
      halt_pids();
      phase_ = Phase::PreStop;
      phase_t_ = 0.0f;
      dual_printf("\r\n[TURN180] Start. target=%d pre=%.0fms post=%.0fms\n",
                  TURN_180_TARGET_PULSES,
                  tuning::kTurn180PreStopS * 1000.0f,
                  tuning::kTurn180PostStopS * 1000.0f);
    }
    race_turn_req_ = false;
  }

  switch (phase_) {
    case Phase::Idle:
      return false;

    case Phase::PreStop:
      phase_t_ += actual_dt;
      motors_zero();
      halt_pids();
      if (phase_t_ >= tuning::kTurn180PreStopS) {
        start_p1_ = m1_.get_raw_pulses();
        start_p2_ = m2_.get_raw_pulses();
        phase_ = Phase::Turn;
        phase_t_ = 0.0f;
      }
      return true;

    case Phase::Turn: {
      phase_t_ += actual_dt;
      const int d1 = std::abs(m1_.get_raw_pulses() - start_p1_);
      const int d2 = std::abs(m2_.get_raw_pulses() - start_p2_);
      const int d_avg = (d1 + d2) / 2;
      const int remaining = TURN_180_TARGET_PULSES - d_avg;
      const float pwm = (remaining > kFinePulseWindow) ? kPwmCmdFast : kPwmCmdFine;
      m1_.set_pwm_command(-pwm);
      m2_.set_pwm_command(pwm);
      if (d_avg >= TURN_180_TARGET_PULSES || phase_t_ >= kTimeoutS) {
        motors_zero();
        halt_pids();
        dual_printf("\r\n[TURN180] Done. target=%d d=%d/%d avg=%d t=%.0fms\n",
                    TURN_180_TARGET_PULSES, d1, d2, d_avg, phase_t_ * 1000.0f);
        phase_ = Phase::PostStop;
        phase_t_ = 0.0f;
      }
      return true;
    }

    case Phase::PostStop:
      phase_t_ += actual_dt;
      motors_zero();
      halt_pids();
      if (phase_t_ >= tuning::kTurn180PostStopS) {
        phase_ = Phase::Idle;
        phase_t_ = 0.0f;
        completed_ = true;
      }
      return true;
  }
  return false;
}
