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

static constexpr float kMaxSpeed = 2.0f;
static constexpr float kDefaultRaceBaseSpeed = 0.5f;
static constexpr int kMotorPwmPeriodUs = 50;
// Steering-to-differential-speed scaling. With steer in [-out_max, +out_max] of the line PID,
// max wheel-speed differential = kSteerGain * out_max. Tune jointly with race_base_speed.
static constexpr float kSteerGain = 0.9f;
// Race control loop period (Phase B). 5 ms = 200 Hz outer/inner cascade.
static constexpr int kRaceLoopPeriodMs = 5;
// Race telemetry print period.
static constexpr int kRaceTelemetryMs = 200;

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
    {0.75f, 0.00f, 0.20f},
    -0.8f,
    0.8f,
    30.0f,
    2.0f,
    true,
};

static constexpr LineFollowerConfig kLineFollower = {
    {-2.0f, -1.0f, 0.0f, 1.0f, 2.0f},
    {true, true, true, true, true},
    0.04f,
    0.05f,
};

static constexpr SensorProcessingConfig kSensorProcessing = {
    0.55f,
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
