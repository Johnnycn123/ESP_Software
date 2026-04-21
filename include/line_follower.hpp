#ifndef LINE_FOLLOWER_HPP
#define LINE_FOLLOWER_HPP

#include "pid_controller.hpp"

struct LineFollowerConfig {
  float front_weights[5] = {0.0f, -1.0f, 0.0f, 1.0f, 0.0f}; // use S2,S3,S4 only
  bool valid_front[5] = {false, true, true, true, false};
  float track_threshold = 0.16f;
  float center_deadband = 0.06f;    // ignore tiny residual error near center
  float differentiation_threshold = 0.05f;
};

struct LineFollowOutput {
  float line_pos = 0.0f;
  float steer = 0.0f;
  float confidence = 0.0f;
  int last_seen_side = 0;  // -1 left, +1 right, 0 unknown
};

class LineFollower {
public:
  LineFollower(PIDController& line_pid, const LineFollowerConfig& cfg = LineFollowerConfig()) noexcept;

  LineFollowOutput update(const float sensors[6], float dt) noexcept;
  void reset() noexcept;
  void set_config(const LineFollowerConfig& cfg) noexcept { cfg_ = cfg; }
  const LineFollowerConfig& get_config() const noexcept { return cfg_; }

private:
  PIDController& line_pid_;
  LineFollowerConfig cfg_;
  float last_line_pos_;
  int last_seen_side_;
};

#endif
