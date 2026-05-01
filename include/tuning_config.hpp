#ifndef TUNING_CONFIG_HPP
#define TUNING_CONFIG_HPP

#include "line_follower.hpp"

namespace tuning {

struct PidGains {
  float kp;
  float ki;
  float kd;
};

struct PidControllerConfig {
  PidGains gains;
  float out_min;
  float out_max;
  float derivative_limit;
  float integral_limit;
  bool anti_windup;
};

struct SensorProcessingConfig {
  float lpf_alpha;
  float white_level[6];
  float black_level[6];
};

struct RuntimeTuning {
  PidGains left_speed_gains;
  PidGains right_speed_gains;
  PidGains line_gains;
  float race_base_speed;
  bool speed_gains_dirty;
  bool line_gains_dirty;
};

static constexpr float kMaxSpeed = 1.2f;
static constexpr float kDefaultRaceBaseSpeed = 0.5f;
static constexpr int kMotorPwmPeriodUs = 50;

static constexpr PidControllerConfig kLeftSpeedPid = {
    {0.5f, 1.0f, 0.0f},
    -1.0f,
    1.0f,
    1.0e6f,
    0.0f,
    true,
};

static constexpr PidControllerConfig kRightSpeedPid = {
    {0.5f, 1.0f, 0.0f},
    -1.0f,
    1.0f,
    1.0e6f,
    0.0f,
    true,
};

static constexpr PidControllerConfig kLinePid = {
    {1.55f, 0.02f, 0.12f},
    -0.8f,
    0.8f,
    3.0f,
    1.0f,
    true,
};

static constexpr LineFollowerConfig kLineFollower = {
    {0.0f, -1.0f, 0.0f, 1.0f, 0.0f},
    {false, true, true, true, false},
    0.028f,
    0.05f,
};

static constexpr SensorProcessingConfig kSensorProcessing = {
    0.32f,
    {0.93f, 0.93f, 0.93f, 0.93f, 0.93f, 0.93f},
    {0.06f, 0.06f, 0.06f, 0.06f, 0.06f, 0.06f},
};

inline RuntimeTuning make_runtime_tuning() noexcept {
  return {
      kLeftSpeedPid.gains,
      kRightSpeedPid.gains,
      kLinePid.gains,
      kDefaultRaceBaseSpeed,
      false,
      false,
  };
}

}  // namespace tuning

#endif
