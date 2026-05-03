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
  int strobe_settle_us;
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
  bool load_governor_enabled;
  bool serial_verbose_enabled;
  bool speed_gains_dirty;
  bool line_gains_dirty;
};

static constexpr float kMaxSpeed = 2.4f;
static constexpr float kDefaultRaceBaseSpeed = 0.5f;
static constexpr int kMotorPwmPeriodUs = 50;
static constexpr float kSteerGain = 1.0f;

// Corner-aware base-speed scheduling.
//   dynamic_base = race_base_speed * max(kCornerMinScale, 1 - kCornerSlowdownGain * |line_pos|)
// At gain=0.95, min=0.24:
//   |pos|=0.0 -> 100% base   (straight)
//   |pos|=0.2 -> 81% base    (early corner detection)
//   |pos|=0.4 -> 62% base    (mid-curve)
//   |pos|=0.8+ -> 24% base   (clamped, severe offset)
// Avoid collapsing to 0.3 m/s; the car needs wheel speed to keep steering.
static constexpr float kCornerSlowdownGain = 0.95f;
static constexpr float kCornerMinScale = 0.24f;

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
// kLookAheadHigh = 0.90 keeps clean straights fast, while kLookAheadMinScale
// = 0.28 brakes hard once S6 sees a sharp curve ahead.
static constexpr float kLookAheadHigh = 0.90f;
static constexpr float kLookAheadLow = 0.30f;
static constexpr float kLookAheadMinScale = 0.28f;

// S6 cannot tell turn direction by itself, but when it drops while the front
// array already has a small signed offset, add a modest feed-forward steer in
// that direction. This starts yaw before the weighted position has grown large.
static constexpr float kLookAheadSteerHigh = 0.86f;
static constexpr float kLookAheadSteerLow = 0.35f;
static constexpr float kLookAheadSteerMinPos = 0.05f;
static constexpr float kLookAheadSteerFullPos = 0.26f;
static constexpr float kLookAheadSteerMax = 0.42f;
static constexpr float kLookAheadSignSwitchPos = 0.12f;
static constexpr float kLookAheadSignReleaseTurn = 0.08f;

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
//   - kStraightBoostScale = 1.14: modest boost on clean, centered straights.
//   - The fade window makes boost taper before position slowdown takes over.
static constexpr float kStraightBoostFullPos = 0.04f;
static constexpr float kStraightBoostOffPos = 0.10f;
static constexpr float kStraightS3Thresh = 0.85f;
static constexpr float kStraightS6Thresh = 0.86f;
static constexpr float kStraightBoostScale = 1.14f;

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
// Race control loop period. 1 ms runs line sensing, outer steering, motor PWM,
// and speed PID at 1 kHz. Motor::update_speed() reads the encoder every tick
// but reports a short rolling-window speed estimate, so the PID does not see
// raw 1 ms pulse quantization.
static constexpr int kRaceLoopPeriodMs = 1;
static constexpr float kSpeedSensePeriodS = 0.001f;
// Race telemetry print period.
static constexpr int kRaceTelemetryMs = 200;
// Serial/BLE telemetry verbosity. Default ON for tuning. Disable at runtime
// with BLE 'LOG:0' to keep only short RUN status plus essential state messages.
static constexpr bool kSerialVerboseDefaultEnabled = true;
static constexpr int kRaceShortTelemetryMs = 1000;

// Anti-chatter limiters for the fast outer loop. The sensor loop can run at
// 1 kHz, but the chassis and encoder feedback cannot follow instant full-scale
// reversals. Limit command slope instead of heavily filtering the sensor data.
static constexpr float kSteerCorrectionSlewPerS = 70.0f;
static constexpr float kWheelTargetSlewPerS = 58.0f;
static constexpr float kCornerSteerCorrectionSlewPerS = 190.0f;
static constexpr float kCornerWheelTargetSlewPerS = 230.0f;
static constexpr float kCornerModeLowPos = 0.06f;
static constexpr float kCornerModeFullPos = 0.32f;
static constexpr float kCornerTorqueKick = 0.14f;

// High-speed overshoot damping.
// The latest 2.0 m/s logs show the controller already reaches Ci=1, La=max,
// and Q=max. The failure mode is the next phase: after crossing the line, the
// steer command can reverse from full-left to full-right in one telemetry
// window, which yaws the tail past center. Cap only that first opposite command;
// if the new turn direction persists, normal corner slew lets it build again.
static constexpr float kReverseDampingCornerMin = 0.85f;
static constexpr float kReverseDampingPrevSteer = 0.75f;
static constexpr float kReverseDampingNewSteer = 0.75f;
static constexpr float kReverseDampingOppositeCap = 0.72f;
static constexpr float kReverseDampingHoldS = 0.028f;

// BLE 't' 180-turn sequence. The spot turn itself always uses the empirical
// fixed 550-pulse target in motor.hpp; these waits let the chassis settle
// before and after the encoder-counted turn.
static constexpr float kTurn180PreStopS = 0.10f;
static constexpr float kTurn180PostStopS = 0.10f;

// Straight-line load governor for uphill/high-friction sections.
// Default is OFF. Enable at runtime with BLE 'LG:1' or change this constant.
static constexpr bool kLoadGovernorDefaultEnabled = false;
// If a clean straight needs >80% average PWM to chase the requested speed, the
// controller lowers the straight target cap until the motor has steering margin
// again. This is deliberately disabled for corners so hard turn braking does not
// masquerade as a climb. The race course's uphill section is assumed to be
// straight-only; this governor intentionally ignores non-straight samples.
static constexpr float kLoadGovernorPwmLimit = 0.80f;
static constexpr float kLoadGovernorReleasePwm = 0.68f;
static constexpr float kLoadGovernorDetectS = 0.08f;
static constexpr float kLoadGovernorReleaseS = 0.18f;
static constexpr float kLoadGovernorStartGraceS = 0.35f;
static constexpr float kLoadGovernorStraightPos = 0.08f;
static constexpr float kLoadGovernorStraightSteer = 0.22f;
static constexpr float kLoadGovernorStraightCorner = 0.18f;
static constexpr float kLoadGovernorMinTarget = 1.20f;
static constexpr float kLoadGovernorMinActualSpeed = 0.80f;
static constexpr float kLoadGovernorSpeedError = 0.18f;
static constexpr float kLoadGovernorMinCap = 1.10f;
static constexpr float kLoadGovernorDropPerS = 3.0f;
static constexpr float kLoadGovernorRecoverPerS = 0.45f;

// Auto stop after the 180 turn.
// Sensor normalization is black ~= 0.0 and high-reflectance line ~= 1.0.
// After BLE 't' completes, first latch that the return path has been reacquired,
// then stop on a short, confirmed low-confidence line-loss event.
static constexpr bool kAutoStopAfterTurnEnabled = true;
static constexpr int kAutoStopAcquireFrames = 35;
static constexpr float kAutoStopAcquireConfidence = 1.00f;
static constexpr float kAutoStopAcquirePos = 0.25f;
static constexpr float kAutoStopAcquireS3 = 0.70f;
static constexpr float kAutoStopAcquireS6 = 0.55f;
static constexpr int kAutoStopLostConfirmFrames = 50;
static constexpr float kAutoStopLostFrontConfidence = 0.55f;
static constexpr float kAutoStopLostSensorThreshold = 0.18f;
static constexpr int kAutoStopLostDarkFrontSensors = 4;
static constexpr float kAutoStopLostS3Max = 0.18f;
static constexpr float kAutoStopLostS6Max = 0.35f;
static constexpr float kAutoStopStraightTargetDiffMax = 0.40f;
static constexpr float kAutoStopStraightWheelDiffMax = 0.60f;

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
// P+I+D profile for the fast outer loop. D is deliberately small and tightly
// derivative-limited: it should brake rapid position motion, not dominate the
// sign of the correction on 2 ms sensor jumps. I is also tightly bounded so it
// removes sustained corner bias without storing enough energy to overshoot.
static constexpr PidControllerConfig kLinePid = {
    {1.55f, 0.015f, 0.16f},
    -1.60f,
    1.60f,
    1.3f,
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
    0.12f,   // derivative_deadband
    1.00f,   // solid_confidence
    3.00f,   // flood_confidence: all-white/strong-reflection rejection
    0.75f,   // flood_hold_pos
    1.00f,   // flood_steer_scale
};

static constexpr SensorProcessingConfig kSensorProcessing = {
    0.85f,
    120,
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
      kLoadGovernorDefaultEnabled,
      kSerialVerboseDefaultEnabled,
      false,
      false,
  };
}

}  // namespace tuning

#endif
