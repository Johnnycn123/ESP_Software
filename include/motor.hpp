#ifndef MOTOR_HPP
#define MOTOR_HPP

#include "QEI.h"
#include "mbed.h"
#include <cstdint>

/**
 * Motor class - Pure Hardware Abstraction Layer (HAL)
 * 
 * Decoupled from all control logic. This class is responsible ONLY for:
 * - Reading encoder pulses and computing wheel speed (Sense)
 * - Driving PWM and direction pins (Act)
 * 
 * All PI control, trajectory planning, and higher-level logic is moved to
 * external control loops in main.cpp. This enables unified time-base control
 * for cascade systems (outer loop: line-following PD, inner loop: wheel speed PI).
 * 
 * Architecture Benefits:
 * - Real-time determinism: No hidden Ticker, external loops control all timing
 * - State visibility: Speed preserves sign (positive = forward, negative = backward)
 * - Modularity: Motor is stateless hardware driver; control loops are decoupled
 * - Bidirectional support: Full support for reverse, differential steering, field rotation
 */

// Motor direction constants
constexpr int M1_FWD  = 0;
constexpr int M1_BACK = 1;
constexpr int M2_FWD  = 1;
constexpr int M2_BACK = 0;

// Motor parameters
constexpr float WHEEL_RADIUS = 0.036f;     ///< Wheel radius in meters (Ø72 mm drive wheel)
/** Distance between left/right drive wheel ground contact points (m). Nominal ~140–150 mm; tune to tape measure. */
constexpr float ROBOT_TRACK_WIDTH_M = 0.145f;
constexpr int   ENCODER_PPR  = 256;        ///< Encoder pulses per revolution (CPR/4 for QEI)
constexpr int   PWM_PERIOD_US = 50;        ///< PWM period in microseconds (20 kHz)

/*
 * --- BLE 180° in-place turn: kinematic pulse count (reference only) ---
 *
 * Model: symmetric differential drive, pivot at the midpoint between the two drive wheels (track width W [m],
 * wheel rolling radius R [m]). One wheel commanded forward, the other backward with equal magnitude; body
 * yaw Δθ = π rad (180°).
 *
 *   (1) Arc length traced by each wheel contact (half the track sweeps a semicircle):
 *         s = (W / 2) · Δθ = (W / 2) · π
 *
 *   (2) Wheel rotation in revolutions (circumference 2πR):
 *         n = s / (2πR) = (W/2)·π / (2πR) = W / (4R)
 *
 *   (3) Encoder pulse count per wheel (PPR = pulses per full wheel revolution, must match QEI/getPulses()):
 *         N_kin = PPR · n = PPR · W / (4R)
 *
 * Implemented as TURN_180_KINEMATIC_PULSES below (e.g. PPR=256, W=0.145 m, R=0.036 m → N_kin ≈ 258).
 *
 * --- Mismatch with measured / legacy stop count (needs further optimization) ---
 *
 * Firmware uses TURN_180_TARGET_PULSES = (ENCODER_PPR * 43) / 20 for the BLE turn stop condition because field
 * tests matched ~180° body rotation on this chassis. That value (~550) is much larger than N_kin (~258), so the
 * ideal kinematic model does not match reality. Likely contributors: wheel slip during spot turn, actual turn
 * center vs geometric mid-track, uneven friction, and/or ENCODER_PPR not matching true pulses per revolution from
 * getPulses(). Do not treat N_kin as calibrated until encoder rev tests and pivot geometry are validated; closing
 * this gap (sensor fusion, gyro, or empirical calibration) is follow-on work.
 */
constexpr float TURN_180_KINEMATIC_PULSES =
    (static_cast<float>(ENCODER_PPR) * ROBOT_TRACK_WIDTH_M) / (4.0f * WHEEL_RADIUS);
/** Empirical stop pulse count used by application (legacy); see block comment above vs TURN_180_KINEMATIC_PULSES. */
constexpr int TURN_180_TARGET_PULSES = (ENCODER_PPR * 43) / 20;
/** Ratio empirical / kinematic; documents how far the simple model is from field behavior (not a control gain). */
constexpr float TURN_180_FIELD_GAIN =
    static_cast<float>(TURN_180_TARGET_PULSES) / TURN_180_KINEMATIC_PULSES;

class Motor {
private:
  /// Hardware interfaces
  DigitalOut dir_pin_;      ///< Direction control GPIO
  DigitalOut bipolar_pin_;  ///< Bipolar enable GPIO
  PwmOut     pwm_;          ///< PWM speed control
  QEI        encoder_;      ///< Quadrature encoder interface

  /// Speed tracking
  int previous_pulses_;     ///< Pulse count from last update_speed() call
  float current_speed_mps_; ///< Current wheel speed in m/s (with sign)
  
  /// Direction mapping (determined at construction)
  int forward_dir_;         ///< GPIO state for forward motion (M1_FWD or M2_FWD)
  int backward_dir_;        ///< GPIO state for backward motion (M1_BACK or M2_BACK)

  // Private copy/move constructors - Motor is non-copyable
  Motor(const Motor&) = delete;
  Motor(Motor&&) = delete;
  Motor& operator=(const Motor&) = delete;
  Motor& operator=(Motor&&) = delete;

public:
  /**
   * Constructor for Motor class (pure HAL, no timing)
   * 
   * @param dir_pin    GPIO pin for direction control
   * @param bip_pin    GPIO pin for bipolar enable
   * @param pwm_pin    PWM output pin for speed control
   * @param period_us  PWM period in microseconds (typically 50 for 20kHz)
   * @param enc_cha    Encoder channel A pin
   * @param enc_chb    Encoder channel B pin
   * @param fwd_dir    GPIO state for forward direction (0 or 1)
   * @param bwd_dir    GPIO state for backward direction (0 or 1)
   */
  Motor(PinName dir_pin, PinName bip_pin, PinName pwm_pin, 
        int period_us, PinName enc_cha, PinName enc_chb,
        int fwd_dir = 0, int bwd_dir = 1) noexcept;

  ~Motor() = default;

  // ========== Sense (Read Encoder) ==========

  /**
   * Update the motor speed calculation from encoder.
   * MUST be called periodically by external control loop at fixed frequency.
   * 
   * @param dt Time elapsed since last call, in seconds
   * 
   * @note This is the ONLY place where speed is computed. No hidden Ticker.
   *       Signs are preserved: positive = forward motion, negative = reverse.
   */
  void update_speed(float dt) noexcept;

  /**
   * Get the current wheel speed in m/s.
   * 
   * @return Speed with sign: positive = forward, negative = backward
   */
  float get_speed_mps() const noexcept { return current_speed_mps_; }

  // ========== Act (Drive Motor) ==========

  /**
   * Set motor driving command via normalized PWM output [-1.0, 1.0].
   * 
   * Decouples control signal from hardware constraints:
   * - Handles sign → direction mapping (u >= 0: forward, u < 0: backward)
   * - Applies hardware inversion (PWM is inverted: write 1.0-|u| for |u| duty cycle)
   * 
   * @param u Control signal in range [-1.0, 1.0]
   *          - Positive: forward motion, |u| sets speed
   *          - Negative: backward motion, |u| sets speed
   * 
   * @note Automatically clamps to [-1.0, 1.0]
   */
  void set_pwm_command(float u) noexcept;

  // ========== Direction Control ==========

  /**
   * Set direction pin state directly.
   * 
   * @param direction GPIO state (0 or 1)
   */
  void set_dir(int direction) noexcept;

  /**
   * Get current direction pin state.
   * 
   * @return 0 or 1 depending on direction pin
   */
  int get_dir() const noexcept;

  /**
   * Toggle direction (forward ↔ backward).
   */
  void toggle_dir() noexcept;

  // ========== Low-level Utilities ==========

  /**
   * Read current PWM duty cycle [0.0, 1.0].
   */
  float read_pwm() const noexcept { return const_cast<PwmOut&>(pwm_).read(); }
  
  /**
   * Get raw pulse count from encoder.
   */
  int get_raw_pulses() const noexcept { return const_cast<QEI&>(encoder_).getPulses(); }
};

#endif // MOTOR_HPP
