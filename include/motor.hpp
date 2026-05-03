#ifndef MOTOR_HPP
#define MOTOR_HPP

#include "QEI.h"
#include "mbed.h"
#include <array>
#include <cstdint>

/** Motor HAL: encoder speed (Sense) and PWM/direction (Act). Control loops live outside; no internal Ticker. */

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

/** Ideal 180 spot-turn pulses per wheel: N_kin = PPR * W / (4R). Field stop uses TURN_180_TARGET_PULSES (slip/geometry). */
constexpr float TURN_180_KINEMATIC_PULSES =
    (static_cast<float>(ENCODER_PPR) * ROBOT_TRACK_WIDTH_M) / (4.0f * WHEEL_RADIUS);
/** Empirical stop count (chassis-tuned); compare to TURN_180_KINEMATIC_PULSES. */
constexpr int TURN_180_TARGET_PULSES = (ENCODER_PPR * 43) / 20;
/** TURN_180_TARGET_PULSES / TURN_180_KINEMATIC_PULSES (documentation only). */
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

  static constexpr int kSpeedEstimateWindowSamples = 4;
  std::array<int, kSpeedEstimateWindowSamples> speed_delta_history_;
  std::array<float, kSpeedEstimateWindowSamples> speed_dt_history_;
  int speed_history_index_;
  int speed_history_count_;
  int speed_window_pulses_;
  float speed_window_dt_;
  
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
   * The encoder is sampled every call, but speed is estimated over a short
   * rolling pulse/time window to avoid 1 ms quantization noise.
   * 
   * @param dt Time elapsed since last call, in seconds
   * 
   * @note This is the ONLY place where speed is computed. No hidden Ticker.
   *       Signs are preserved: positive = forward motion, negative = reverse.
   */
  void update_speed(float dt) noexcept;

  /**
   * Clear speed estimator history and anchor pulse count to current encoder.
   * Use when switching modes or starting a race to avoid stale pulse windows.
   */
  void reset_speed_estimator() noexcept;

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
