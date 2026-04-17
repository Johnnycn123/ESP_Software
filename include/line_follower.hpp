#ifndef LINE_FOLLOWER_HPP
#define LINE_FOLLOWER_HPP

#include "pid_controller.hpp"

enum class LineState {
  TRACKING = 0,
  PRE_LOST,
  LOST,
  RECOVERING
};

struct LineFollowerConfig {
  float front_weights[5] = {0.0f, -1.0f, 0.0f, 1.0f, 0.0f}; // use S2,S3,S4 only
  bool valid_front[5] = {false, true, true, true, false};
  float track_threshold = 0.16f;
  float pre_lost_threshold = 0.06f;
  float look_ahead_trigger = 0.60f; // sensor6 threshold
  float center_deadband = 0.06f;    // ignore tiny residual error near center
  float pre_lost_steer_scale = 0.70f; // soften correction when confidence drops
  float recover_steer = 0.46f;
  float recovering_steer = 0.28f;
  float lost_hold_time_s = 0.25f;      // short straight run before sweeping
  float lost_sweep_period_s = 0.35f;   // direction flip period in LOST
};

struct LineFollowOutput {
  float line_pos = 0.0f;
  float steer = 0.0f;
  float confidence = 0.0f;
  int last_seen_side = 0;  // -1 left, +1 right, 0 unknown
  bool look_ahead_hit = false;
  LineState state = LineState::TRACKING;
};

class LineFollower {
public:
  LineFollower(PIDController& line_pid, const LineFollowerConfig& cfg = LineFollowerConfig()) noexcept;

  LineFollowOutput update(const float sensors[6], float dt) noexcept;
  void reset() noexcept;
  void set_config(const LineFollowerConfig& cfg) noexcept { cfg_ = cfg; }
  LineState get_state() const noexcept { return state_; }

private:
  PIDController& line_pid_;
  LineFollowerConfig cfg_;
  LineState state_;
  float last_line_pos_;
  int last_seen_side_;
  bool has_seen_line_;
  float lost_time_s_;
  float sweep_phase_s_;
  int sweep_dir_;
};

#endif
