#include "line_follower.hpp"

#include <cmath>

LineFollower::LineFollower(PIDController& line_pid, const LineFollowerConfig& cfg) noexcept
  : line_pid_(line_pid), cfg_(cfg), state_(LineState::TRACKING), last_line_pos_(0.0f), last_seen_side_(0),
    has_seen_line_(false), lost_time_s_(0.0f), sweep_phase_s_(0.0f), sweep_dir_(1) {}

void LineFollower::reset() noexcept {
  state_ = LineState::TRACKING;
  last_line_pos_ = 0.0f;
  last_seen_side_ = 0;
  has_seen_line_ = false;
  lost_time_s_ = 0.0f;
  sweep_phase_s_ = 0.0f;
  sweep_dir_ = 1;
  line_pid_.reset();
}

LineFollowOutput LineFollower::update(const float sensors[6], float dt) noexcept {
  LineFollowOutput out;
  out.state = state_;
  out.last_seen_side = last_seen_side_;

  float weighted_sum = 0.0f;
  float confidence_sum = 0.0f;
  for (int i = 0; i < 5; ++i) {
    if (!cfg_.valid_front[i]) {
      continue;
    }
    const float v = sensors[i];
    weighted_sum += v * cfg_.front_weights[i];
    confidence_sum += v;
  }

  out.confidence = confidence_sum;
  const bool look_ahead_hit = sensors[5] >= cfg_.look_ahead_trigger;
  out.look_ahead_hit = look_ahead_hit;

  if (confidence_sum >= cfg_.track_threshold) {
    state_ = LineState::TRACKING;
  } else if (confidence_sum >= cfg_.pre_lost_threshold) {
    state_ = LineState::PRE_LOST;
  } else if (look_ahead_hit) {
    state_ = LineState::RECOVERING;
  } else {
    state_ = LineState::LOST;
  }

  if (state_ == LineState::TRACKING || state_ == LineState::PRE_LOST) {
    lost_time_s_ = 0.0f;
    sweep_phase_s_ = 0.0f;
    if (confidence_sum > 1e-5f) {
      out.line_pos = weighted_sum / confidence_sum;
    } else {
      out.line_pos = last_line_pos_;
    }

    if (state_ == LineState::TRACKING) {
      has_seen_line_ = true;
    }

    if (out.line_pos > 0.05f) last_seen_side_ = 1;
    if (out.line_pos < -0.05f) last_seen_side_ = -1;

    // Center crossing often indicates error sign flip; clearing I-term reduces overshoot.
    if ((last_line_pos_ < 0.0f && out.line_pos >= 0.0f) || (last_line_pos_ > 0.0f && out.line_pos <= 0.0f)) {
      line_pid_.reset();
    }
    last_line_pos_ = out.line_pos;
    if (fabs(out.line_pos) <= cfg_.center_deadband) {
      // Suppress tiny bias accumulation around center to avoid left-right hunting.
      out.steer = 0.0f;
      line_pid_.reset();
    } else {
      out.steer = line_pid_.update(0.0f, out.line_pos, dt);
      if (state_ == LineState::PRE_LOST) {
        out.steer *= cfg_.pre_lost_steer_scale;
      }
    }
  } else if (state_ == LineState::RECOVERING) {
    lost_time_s_ = 0.0f;
    sweep_phase_s_ = 0.0f;
    out.line_pos = last_line_pos_;
    out.steer = has_seen_line_ ? (-cfg_.recovering_steer * static_cast<float>(last_seen_side_)) : 0.0f;
    line_pid_.reset();
  } else {
    out.line_pos = last_line_pos_;
    if (dt > 0.0f) {
      lost_time_s_ += dt;
      sweep_phase_s_ += dt;
    }

    if (!has_seen_line_) {
      // Start-up safety: never commit to one-side turning before first valid lock.
      out.steer = 0.0f;
    } else if (lost_time_s_ < cfg_.lost_hold_time_s) {
      // Short hold to avoid immediate spin when line momentarily disappears.
      out.steer = 0.0f;
    } else {
      const float period = (cfg_.lost_sweep_period_s > 0.05f) ? cfg_.lost_sweep_period_s : 0.35f;
      if (sweep_phase_s_ >= period) {
        sweep_phase_s_ = 0.0f;
        sweep_dir_ = -sweep_dir_;
      }
      // First sweep direction follows last seen side, then alternates to avoid one-way circling.
      const int preferred = (last_seen_side_ == 0) ? 1 : -last_seen_side_;
      const int dir = preferred * sweep_dir_;
      out.steer = cfg_.recover_steer * static_cast<float>(dir);
    }
    line_pid_.reset();
  }

  out.state = state_;
  out.last_seen_side = last_seen_side_;
  return out;
}
