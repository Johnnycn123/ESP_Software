#include "line_follower.hpp"
#include "mbed.h"

#include <cmath>

LineFollower::LineFollower(PIDController& line_pid, const LineFollowerConfig& cfg) noexcept
  : line_pid_(line_pid), cfg_(cfg), last_line_pos_(0.0f), last_seen_side_(0) {}

void LineFollower::reset() noexcept {
  last_line_pos_ = 0.0f;
  last_seen_side_ = 0;
  line_pid_.reset();
}

extern void cease(void);

Timeout stopper;

LineFollowOutput LineFollower::update(const float sensors[6], float dt) noexcept {
  (void)sensors[5];

  LineFollowOutput out;
  out.last_seen_side = last_seen_side_;

  float weighted_sum = 0.0f;
  float confidence_sum = 0.0f;
  int sens_no;
  for (int i = 0; i < 5; ++i) {
    if (!cfg_.valid_front[i]) {
      ++sen_no;
      continue;
    }
    const float v = sensors[i];
    weighted_sum += v * cfg_.front_weights[i];
    confidence_sum += v;
  }
  float average = confidence_sum / sen_no;

  int all_the_same = 0;
  for (int i = 0; i < 5; ++i) {
    if (!cfg_.valid_front[i]) {
      ++sen_no;
      continue;
    }
    if (fabs(sensors[i]-average) < differentiation_threshold) 
      all_the_same++;
  }
  if (all_the_same >= 3) {
   stopper.attach(cease, 0.2f); 
  }

  out.confidence = confidence_sum;

  if (confidence_sum < cfg_.track_threshold) {
    out.line_pos = last_line_pos_;
    out.steer = 0.0f;
    line_pid_.reset();
    out.last_seen_side = last_seen_side_;
    stopper.attach(cease, 0.2f); 
    return out;
  }


  if (confidence_sum > 1e-5f) {
    out.line_pos = weighted_sum / confidence_sum;
  } else {
    out.line_pos = last_line_pos_;
  }

  if (out.line_pos > 0.05f) {
    last_seen_side_ = 1;
  }
  if (out.line_pos < -0.05f) {
    last_seen_side_ = -1;
  }

  if ((last_line_pos_ < 0.0f && out.line_pos >= 0.0f) || (last_line_pos_ > 0.0f && out.line_pos <= 0.0f)) {
    line_pid_.reset();
  }
  last_line_pos_ = out.line_pos;

  if (fabs(out.line_pos) <= cfg_.center_deadband) {
    out.steer = 0.0f;
    line_pid_.reset();
  } else {
    out.steer = line_pid_.update(0.0f, out.line_pos, dt);
  }

  out.last_seen_side = last_seen_side_;
  return out;
}
