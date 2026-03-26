#ifndef MOTOR_HPP
#define MOTOR_HPP

#include "QEI.h"
#include "mbed.h"
#include <cstdint>

#define M1_BACK 1
#define M1_FWD 0
#define M2_BACK 0
#define M2_FWD 1

// old test code for TD1
// to do: remove if unnecessary
#define motors_low \
  motor1.set_speed(0.0f);\
  motor2.set_speed(0.0f);\
  SLEEP(500);\

#define turn_aclkw(span) \
  motor1.set_speed(0.6f);\
  motor2.set_speed(0.0f);\
  SLEEP((span));\

#define turn_clkw(span) \
  motor1.set_speed(0.0f);\
  motor2.set_speed(0.6f);\
  SLEEP((span));\

#define gohalfm(span) \
  motor1.set_speed(0.6f);\
  motor2.set_speed(0.6f);\
  SLEEP((span));\

#define turn_180(span)\
  motor1.set_dir(1);\
  SLEEP(100);\
  motor1.set_speed(0.6f);\
  motor2.set_speed(0.6f);\
  SLEEP((span));\
  motor1.set_dir(0);
#define motors_low \
  motor1.set_speed(0.0f);\
  motor2.set_speed(0.0f);\
  SLEEP(500);\

#define turn_aclkw(span) \
  motor1.set_speed(0.6f);\
  motor2.set_speed(0.0f);\
  SLEEP((span));\

#define turn_clkw(span) \
  motor1.set_speed(0.0f);\
  motor2.set_speed(0.6f);\
  SLEEP((span));\

#define gohalfm(span)\
  motor1.set_speed(0.6f);\
  motor2.set_speed(0.6f);\
  SLEEP((span));\

#define turn_180(span)\
  motor1.set_dir(1);\
  SLEEP(100);\
  motor1.set_speed(0.6f);\
  motor2.set_speed(0.6f);\
  SLEEP((span));\
  motor1.set_dir(0);\


// might be too slow for faster applications
static constexpr int TICKER_PERIOD_US = 20000;

static constexpr int MTR_PRD_US = 50; //changed to 20kHz

static constexpr float WHEEL_RAD = 0.036f;

static_assert((TICKER_PERIOD_US != 0),
              "Ticker period must be non 0 COMPILATION ERROR");

class Motor {
  protected:
  float duty_cycle; // percentage
  int pulse_count;
  int period; // in microseconds
  float current_speed;

//PID Control Variables
  float target_speed;   // Target physical speed (m/s)
  float integral_error; // Accumulated error over time (Integral)
  float Kp;             // Proportional gain (Reaction speed)
  float Ki;             // Integral gain (Overcomes continuous resistance)

  DigitalOut dirOut; // GPIO pin for setting direction
  DigitalOut bipolar; 

  PwmOut pwm;        // speed control of motor
  QEI quad;          // reading the quad enc
  Ticker pulse_sampler;

  void calc_speed(void) noexcept;

public:
  Motor(PinName dirPin, PinName bip, PinName pwmPin, int period_us, PinName chA,
        PinName chB) noexcept;
  // delete misc constructors, OBJECT SHOULD NOT BE COPIED
  Motor(const Motor &) = delete;
  Motor operator=(const Motor &) = delete;
  Motor(const Motor &&) = delete;
  Motor &operator=(const Motor &&) = delete;

  void start() noexcept;
  void suspend() noexcept;
  void resume() noexcept;
  void stop() noexcept;

  void set_dir(int newD) noexcept;
  int get_dir(void) const noexcept;
  void toggle_dir(void) noexcept;

  float read_pwm() noexcept;

  float get_speed(void) const noexcept;
  void set_speed(float speed) noexcept; // input speed as percentage but might
                                        // switch to RPM
};

#endif
