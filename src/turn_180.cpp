#include "turn_180.hpp"

#include <cmath>
#include <cstdlib>

extern void dual_printf(const char* format, ...);

Turn180Controller::Turn180Controller(Motor& m1, Motor& m2, PIDController& line_pid, PIDController& m1_pid,
                                     PIDController& m2_pid, LineFollower& line_follower, lsens& lsensor,
                                     volatile bool& race_turn_req) noexcept
    : m1_(m1), m2_(m2), line_pid_(line_pid), m1_pid_(m1_pid), m2_pid_(m2_pid), line_follower_(line_follower),
      lsensor_(lsensor), race_turn_req_(race_turn_req) {}

void Turn180Controller::reset() noexcept {
  phase_ = Phase::Idle;
  phase_t_ = 0.0f;
  align_phase_t_ = 0.0f;
  align_center_ok_t_ = 0.0f;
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
    dual_printf("\r\n[TURN] Calm %.1fs before encoder turn.\n", kCalmS);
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
        dual_printf("\r\n[TURN] Encoder 180 start. Target(avg): %d | PWM: %.2f\n", tgt, kPwmCmd);
      } else if (++tick_ >= kPrintEvery) {
        tick_ = 0;
        dual_printf("\r[TURN] pre-calm %.2f/%.1fs   ", phase_t_, kCalmS);
      }
      return true;

    case Phase::Turn: {
      phase_t_ += actual_dt;
      const int d1 = std::abs(m1_.get_raw_pulses() - start_p1_);
      const int d2 = std::abs(m2_.get_raw_pulses() - start_p2_);
      const int d_avg = (d1 + d2) / 2;
      m1_.set_pwm_command(-kPwmCmd);
      m2_.set_pwm_command(kPwmCmd);
      if (++tick_ >= kPrintEvery) {
        tick_ = 0;
        dual_printf("\r[TURN] p1:%d p2:%d avg:%d / target:%d t:%.2fs   ", d1, d2, d_avg, tgt, phase_t_);
      }
      if (d_avg >= tgt || phase_t_ >= kTimeoutS) {
        motors_zero();
        halt_pids();
        const bool timed_out = (phase_t_ >= kTimeoutS);
        phase_ = Phase::PostTurnCalm;
        phase_t_ = 0.0f;
        tick_ = 0;
        if (timed_out) {
          dual_printf("\r\n[TURN] Encoder timeout. Calm %.1fs before line align.\n", kCalmS);
        } else {
          dual_printf("\r\n[TURN] Encoder done. Calm %.1fs before line align.\n", kCalmS);
        }
      }
      return true;
    }

    case Phase::PostTurnCalm:
      phase_t_ += actual_dt;
      motors_zero();
      if (phase_t_ >= kCalmS) {
        phase_ = Phase::LineAlign;
        phase_t_ = 0.0f;
        align_phase_t_ = 0.0f;
        align_center_ok_t_ = 0.0f;
        tick_ = 0;
        dual_printf("\r\n[TURN] Line align in place (timeout %.1fs).\n", kAlignTimeoutS);
      } else if (++tick_ >= kPrintEvery) {
        tick_ = 0;
        dual_printf("\r[TURN] post-turn calm %.2f/%.1fs   ", phase_t_, kCalmS);
      }
      return true;

    case Phase::LineAlign: {
      align_phase_t_ += actual_dt;
      float sens[6] = {0.0f};
      lsensor_.read_processed_all(sens, 0);
      LineFollowOutput lf = line_follower_.update(sens, actual_dt);

      float t1 = lf.steer;
      if (t1 > kAlignMaxSpeedMps) t1 = kAlignMaxSpeedMps;
      else if (t1 < -kAlignMaxSpeedMps) t1 = -kAlignMaxSpeedMps;
      const float t2 = -t1;
      const float u1 = m1_pid_.update(t1, m1_.get_speed_mps(), actual_dt);
      const float u2 = m2_pid_.update(t2, m2_.get_speed_mps(), actual_dt);
      m1_.set_pwm_command(u1);
      m2_.set_pwm_command(u2);

      const LineFollowerConfig& acfg = line_follower_.get_config();
      const bool centered =
          (lf.confidence >= acfg.track_threshold) && (std::fabs(lf.line_pos) <= acfg.center_deadband);
      if (centered) {
        align_center_ok_t_ += actual_dt;
      } else {
        align_center_ok_t_ = 0.0f;
      }

      if (++tick_ >= kPrintEvery) {
        tick_ = 0;
        dual_printf("\r[TURN] align pos:%.3f conf:%.3f ok:%.2fs   ", lf.line_pos, lf.confidence,
                    align_center_ok_t_);
      }

      if (align_center_ok_t_ >= kAlignCenterHoldS || align_phase_t_ >= kAlignTimeoutS) {
        motors_zero();
        halt_pids();
        phase_ = Phase::FinalCalm;
        phase_t_ = 0.0f;
        tick_ = 0;
        if (align_center_ok_t_ >= kAlignCenterHoldS) {
          dual_printf("\r\n[TURN] Line centered. Final calm %.1fs.\n", kCalmS);
        } else {
          dual_printf("\r\n[TURN] Align timeout. Final calm %.1fs.\n", kCalmS);
        }
      }
      return true;
    }

    case Phase::FinalCalm:
      phase_t_ += actual_dt;
      motors_zero();
      if (phase_t_ >= kCalmS) {
        phase_ = Phase::Idle;
        line_follower_.reset();
        lsensor_.reset_filter();
        halt_pids();
        dual_printf("\r\n[TURN] Sequence done. Resume line-following.\n");
      } else if (++tick_ >= kPrintEvery) {
        tick_ = 0;
        dual_printf("\r[TURN] final calm %.2f/%.1fs   ", phase_t_, kCalmS);
      }
      return true;
  }
  return false;
}
