#ifndef LINE_FOLLOWER_HPP
#define LINE_FOLLOWER_HPP

#include "pid_controller.hpp"

/**
 * Line follower state machine (no lost-recovery branch).
 *
 *   TRACKING : confidence_sum >= track_threshold       (line is solidly seen)
 *   PRE_LOST : pre_lost_threshold <= confidence_sum < track_threshold
 *              -> still steer, but scale output to soften correction
 *   FLOOD    : confidence_sum is physically implausible for a normal line
 *              -> all/most sensors are saturated, so weighted center is invalid
 *
 * Below pre_lost_threshold we do NOT enter a "LOST" state; instead the line
 * follower simply holds the last position and returns whatever PID gives,
 * scaled by pre_lost_steer_scale. There is intentionally no sweep / recovery.
 */
enum class LineState {
  TRACKING = 0,
  PRE_LOST,
  FLOOD,
};

/**
 * 5-sensor line follower configuration.
 *
 * front_weights are normalized so that |line_pos| <= max(|weight|).
 * Recommended: {-1.0, -0.5, 0, +0.5, +1.0}
 *   - S1/S5 single-on (severe offset)  -> line_pos = ±1.0
 *   - S2/S4 single-on (moderate offset) -> line_pos = ±0.5
 *   - S3    single-on (centered)        -> line_pos =  0
 */
struct LineFollowerConfig {
  float front_weights[5] = {-1.0f, -0.5f, 0.0f, 0.5f, 1.0f};
  bool valid_front[5] = {true, true, true, true, true};
  float center_deadband = 0.04f;
  float track_threshold = 0.30f;       // confidence_sum >= this -> TRACKING
  float pre_lost_threshold = 0.12f;    // reserved (currently unused; kept for tuning)
  float pre_lost_steer_scale = 0.85f;  // soften held-position steering in PRE_LOST
  // Within this band, reset before PID update so steering is effectively
  // proportional-only. This prevents D from amplifying tiny straight-line noise.
  float derivative_deadband = 0.18f;
  // Blending: in TRACKING, line_pos = (1-blend)*last_line_pos + blend*measured,
  //   blend = clamp((Conf - track_threshold) / (solid_confidence - track_threshold), 0, 1).
  // last_line_pos_ is refreshed only when Conf >= solid_confidence (measured raw),
  // so PRE_LOST hold and the blend anchor stay uncorrupted by marginal noise.
  float solid_confidence = 1.00f;
  // If all/most front sensors read white, the weighted average collapses toward
  // zero and looks like a perfect straight. Treat it as invalid instead.
  float flood_confidence = 3.00f;
  // Minimum held position used in FLOOD recovery when the last reliable offset
  // was too close to center to generate enough yaw.
  float flood_hold_pos = 0.75f;
  float flood_steer_scale = 1.00f;
};

struct LineFollowOutput {
  float line_pos = 0.0f;
  float steer = 0.0f;
  float confidence = 0.0f;
  int last_seen_side = 0;  // -1 left, +1 right, 0 unknown
  LineState state = LineState::TRACKING;
};

class LineFollower {
public:
  LineFollower(PIDController& line_pid, const LineFollowerConfig& cfg) noexcept;

  LineFollowOutput update(const float sensors[6], float dt) noexcept;
  void reset() noexcept;
  void set_config(const LineFollowerConfig& cfg) noexcept { cfg_ = cfg; }
  const LineFollowerConfig& get_config() const noexcept { return cfg_; }
  LineState get_state() const noexcept { return state_; }

private:
  PIDController& line_pid_;
  LineFollowerConfig cfg_;
  LineState state_;
  float last_line_pos_;
  int last_seen_side_;
  bool last_signal_weak_;
};

#endif
