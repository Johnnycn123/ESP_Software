#include "line_follower.hpp"

#include <cmath>

LineFollower::LineFollower(PIDController& line_pid, const LineFollowerConfig& cfg) noexcept
  : line_pid_(line_pid), cfg_(cfg), state_(LineState::TRACKING),
    last_line_pos_(0.0f), last_seen_side_(0), last_signal_weak_(true) {}

void LineFollower::reset() noexcept {
  state_ = LineState::TRACKING;
  last_line_pos_ = 0.0f;
  last_seen_side_ = 0;
  last_signal_weak_ = true;
  line_pid_.reset();
}

LineFollowOutput LineFollower::update(const float sensors[6], float dt) noexcept {
  // S6 (look-ahead) intentionally unused in this build.
  (void)sensors[5];

  LineFollowOutput out;
  out.last_seen_side = last_seen_side_;

  // Weighted-average position over the front 5 sensors.
  // weights are in [-1, +1], confidence_sum >= 0 -> line_pos in [-1, +1].
  float weighted_sum = 0.0f;
  float confidence_sum = 0.0f;
  for (int i = 0; i < 5; ++i) {
    if (!cfg_.valid_front[i]) continue;
    const float v = sensors[i];
    weighted_sum += v * cfg_.front_weights[i];
    confidence_sum += v;
  }
  out.confidence = confidence_sum;

  // State decision: FLOOD means the front array is over-saturated; its
  // weighted average is not a valid center-line estimate.
  const bool flood = (confidence_sum >= cfg_.flood_confidence);
  if (flood) {
    state_ = LineState::FLOOD;
  } else if (confidence_sum >= cfg_.track_threshold) {
    state_ = LineState::TRACKING;
  } else {
    state_ = LineState::PRE_LOST;
  }

  // Position estimate:
  //   PRE_LOST: hold last_line_pos_ (same as before).
  //   TRACKING: blend measured weighted average toward last_line_pos_ when Conf
  //     is between track_threshold and solid_confidence — early corner response
  //     without full noise, and no binary cliff when Conf crosses solid.
  if (state_ == LineState::FLOOD) {
    float held = last_line_pos_;
    int side = 0;
    if (held > 0.05f) side = 1;
    else if (held < -0.05f) side = -1;
    else side = last_seen_side_;

    if (side != 0 && fabs(held) < cfg_.flood_hold_pos) {
      held = static_cast<float>(side) * cfg_.flood_hold_pos;
    }
    out.line_pos = held;
  } else if (state_ == LineState::PRE_LOST) {
    out.line_pos = last_line_pos_;
  } else if (confidence_sum > 1e-5f) {
    const float measured = weighted_sum / confidence_sum;
    const float span = cfg_.solid_confidence - cfg_.track_threshold;
    float blend = 1.0f;
    if (span > 1e-5f) {
      blend = (confidence_sum - cfg_.track_threshold) / span;
      if (blend < 0.0f) blend = 0.0f;
      else if (blend > 1.0f) blend = 1.0f;
    } else {
      blend = (confidence_sum >= cfg_.solid_confidence) ? 1.0f : 0.0f;
    }
    out.line_pos = (1.0f - blend) * last_line_pos_ + blend * measured;
  } else {
    out.line_pos = last_line_pos_;
  }

  // Track which side the line was last seen on (useful for telemetry).
  if (out.line_pos > 0.05f) last_seen_side_ = 1;
  if (out.line_pos < -0.05f) last_seen_side_ = -1;

  // Center crossing or weak confidence resets derivative history. This is more
  // stable on the real chassis than carrying D through noisy 1 ms samples.
  const bool zero_cross =
      (last_line_pos_ < 0.0f && out.line_pos >= 0.0f) ||
      (last_line_pos_ > 0.0f && out.line_pos <= 0.0f);
  if (zero_cross) {
    line_pid_.reset();
  }
  const bool signal_weak =
      (state_ != LineState::TRACKING) || (confidence_sum < cfg_.solid_confidence);
  if (signal_weak || last_signal_weak_) {
    line_pid_.reset();
  }
  // Refresh hold anchor only on solid TRK (raw measured), not on blended output.
  if (state_ == LineState::TRACKING && confidence_sum >= cfg_.solid_confidence &&
      confidence_sum < cfg_.flood_confidence && confidence_sum > 1e-5f) {
    last_line_pos_ = weighted_sum / confidence_sum;
  }

  // Steer computation with center deadband.
  // PRE_LOST uses held line_pos, then softens the output so low-confidence
  // frames do not keep hammering full correction from stale data.
  const float pos_abs = fabs(out.line_pos);
  if (pos_abs <= cfg_.center_deadband) {
    out.steer = 0.0f;
    line_pid_.reset();
  } else {
    if (pos_abs <= cfg_.derivative_deadband) {
      line_pid_.reset();
    }
    out.steer = line_pid_.update(0.0f, out.line_pos, dt);
    if (state_ == LineState::PRE_LOST) {
      out.steer *= cfg_.pre_lost_steer_scale;
    } else if (state_ == LineState::FLOOD) {
      out.steer *= cfg_.flood_steer_scale;
    }
  }

  last_signal_weak_ = signal_weak;
  out.state = state_;
  out.last_seen_side = last_seen_side_;
  return out;
}
