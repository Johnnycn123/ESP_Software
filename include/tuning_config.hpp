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
  // Per-motor PWM trim, applied after the inner-loop PID output.
  // Used to compensate for hardware asymmetry (motor strength, wheel friction,
  // gearing) that causes drift on a straight. BLE: 'T1:x.xx', 'T2:x.xx'.
  // Empirically motor1 (right wheel) ran ~5% faster -> default 0.95.
  float motor1_trim;
  float motor2_trim;
  bool speed_gains_dirty;
  bool line_gains_dirty;
};

static constexpr float kMaxSpeed = 2.0f;
static constexpr float kDefaultRaceBaseSpeed = 0.5f;
static constexpr int kMotorPwmPeriodUs = 50;
static constexpr float kSteerGain = 1.0f;

// Corner-aware base-speed scheduling.
//   dynamic_base = race_base_speed * max(kCornerMinScale, 1 - kCornerSlowdownGain * |line_pos|)
// At gain=0.75, min=0.55:
//   |pos|=0.0 -> 100% base   (straight)
//   |pos|=0.2 -> 85% base    (early corner detection)
//   |pos|=0.4 -> 70% base    (mid-curve)
//   |pos|=0.6+ -> 55% base   (clamped, severe offset)
// Avoid collapsing to 0.3 m/s; the car needs wheel speed to keep steering.
static constexpr float kCornerSlowdownGain = 0.95f;
static constexpr float kCornerMinScale = 0.28f;

// Look-ahead slowdown using S6 (forward-mounted sensor).
// S6 is the only sensor that "sees" what's in front of the car — it stays
// high on straights and drops well BEFORE S1-S5 detect a curve. Empirically:
//   straight        -> S6 ~ 0.75 .. 1.00
//   approaching arc -> S6 ~ 0.30 .. 0.50  (Pos is still small here!)
//   in-corner       -> S6 ~ 0.03 .. 0.10
// Mapping:
//   S6 >= kLookAheadHigh -> 100% scale (straight, full speed)
//   S6 <= kLookAheadLow  -> kLookAheadMinScale (clamped, sharp curve ahead)
//   linear interpolation in between.
//
// kLookAheadHigh = 0.85 starts bleeding speed before S6 fully drops, while
// kLookAheadMinScale = 0.55 keeps enough forward speed for yaw authority.
static constexpr float kLookAheadHigh = 0.72f;
static constexpr float kLookAheadLow = 0.20f;
static constexpr float kLookAheadMinScale = 0.32f;

// Straight-line boost uses S3/S6 plus a soft |line_pos| fade window.
//   Gate: S3 and S6 must agree that the car is on a clean straight.
//   Position: full boost at kStraightBoostFullPos, zero by kStraightBoostOffPos.
//     S3        > kStraightS3Thresh
//     S6        > kStraightS6Thresh
//   Magnitude: when gated open, scale ramps linearly with S6 quality:
//     S6 = kStraightS6Thresh -> scale = 1.00 (no boost yet)
//     S6 = 1.00              -> scale = kStraightBoostScale (full boost)
//
// Tuning rationale:
//   - kStraightS3Thresh/kStraightS6Thresh = 0.85: full RV is allowed only on a
//     very clean straight. Otherwise the look-ahead slowdown path stays active.
//   - kStraightBoostScale = 1.28: full boost on clean, centered straights.
//   - The fade window makes boost taper before position slowdown takes over.
static constexpr float kStraightBoostFullPos = 0.04f;
static constexpr float kStraightBoostOffPos = 0.14f;
static constexpr float kStraightS3Thresh = 0.85f;
static constexpr float kStraightS6Thresh = 0.68f;
static constexpr float kStraightBoostScale = 1.28f;

// Per-wheel TARGET trim defaults. Applied to the commanded wheel speed
// BEFORE the inner-loop PID, so the loop closes on a deliberately
// asymmetric target.
//
// Why target-level instead of PWM-level:
//   At sub-saturated speeds, the inner PID's integral term fully
//   compensates any constant PWM scaling — so a PWM trim of 0.88 has
//   ZERO effect on actual encoder speed at, say, RV=0.5 m/s. A target
//   trim creates a permanent encoder-visible offset that drives a real
//   physical speed difference (compensating wheel-radius mismatch etc.).
//
// Calibrate with outer PID disabled (OP:0 OI:0 OD:0) on a clean straight,
// preferably at a moderate speed (RV=0.5 .. 1.0) where the inner PID is
// not saturating:
//   - Drifts LEFT  -> motor1 (right wheel) pushes more -> reduce kMotor1Trim
//   - Drifts RIGHT -> motor2 (left wheel)  pushes more -> reduce kMotor2Trim
// Iterate in steps of 0.02 .. 0.03 via BLE: 'T1:0.95', 'T2:1.00'.
//
// Default kMotor1Trim = 0.98: empirically calibrated on this chassis (the
// right wheel runs ~2% faster than the left at sub-saturated speeds).
// Adjust if hardware changes (battery, tires, motors).
static constexpr float kMotor1Trim = 0.98f;
static constexpr float kMotor2Trim = 1.00f;
// Race control loop period (Phase B). 2 ms = 500 Hz sensor/outer-loop cascade.
// Encoder speed is sampled on a longer window below to avoid making velocity
// quantization worse.
static constexpr int kRaceLoopPeriodMs = 2;
static constexpr float kSpeedSensePeriodS = 0.006f;
// Race telemetry print period.
static constexpr int kRaceTelemetryMs = 200;

static constexpr PidControllerConfig kLeftSpeedPid = {
    {1.15f, 2.0f, 0.0f},
    -1.0f,
    1.0f,
    1.0e6f,
    0.0f,
    true,
};

static constexpr PidControllerConfig kRightSpeedPid = {
    {1.15f, 2.0f, 0.0f},
    -1.0f,
    1.0f,
    1.0e6f,
    0.0f,
    true,
};

// Outer (line) PID defaults.
// P+I+D profile for the 500 Hz outer loop. D is deliberately small and tightly
// derivative-limited: it should brake rapid position motion, not dominate the
// sign of the correction on 2 ms sensor jumps. I is also tightly bounded so it
// removes sustained corner bias without storing enough energy to overshoot.
static constexpr PidControllerConfig kLinePid = {
    {1.55f, 0.02f, 0.30f},
    -1.60f,
    1.60f,
    2.0f,
    2.0f,
    true,
};

// 5-sensor line follower with normalized weights:
//   S1/S5 single-on -> line_pos = ±1.0  (severe offset)
//   S2/S4 single-on -> line_pos = ±0.5  (moderate offset)
//   S3    single-on -> line_pos =  0    (centered)
// confidence thresholds tuned for processed (0..1) sensor readings: a healthy
// line under one sensor gives ~0.6..0.9, so >= 0.30 = TRACKING is robust.
static constexpr LineFollowerConfig kLineFollower = {
    {-1.0f, -0.5f, 0.0f, 0.5f, 1.0f},
    {true, true, true, true, true},
    0.04f,   // center_deadband
    0.30f,   // track_threshold
    0.12f,   // pre_lost_threshold
    0.85f,   // pre_lost_steer_scale
    0.18f,   // derivative_deadband
    1.00f,   // solid_confidence
};

static constexpr SensorProcessingConfig kSensorProcessing = {
    0.85f,
    {0.93f, 0.93f, 0.93f, 0.93f, 0.93f, 0.93f},
    {0.06f, 0.06f, 0.06f, 0.06f, 0.06f, 0.06f},
};

inline RuntimeTuning make_runtime_tuning() noexcept {
  return {
      kLeftSpeedPid.gains,
      kRightSpeedPid.gains,
      kLinePid.gains,
      kDefaultRaceBaseSpeed,
      kMotor1Trim,
      kMotor2Trim,
      false,
      false,
  };
}

}  // namespace tuning

#endif
