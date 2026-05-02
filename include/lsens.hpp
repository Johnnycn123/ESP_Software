#ifndef LSENS_HPP
#define LSENS_HPP
#include "mbed.h"
#include <array>
#include <functional>

class lsens {
protected:
  AnalogIn s1;
  AnalogIn s2;
  AnalogIn s3;
  AnalogIn s4;
  AnalogIn s5;
  AnalogIn s6;
  
  DigitalOut en1;
  DigitalOut en2;
  DigitalOut en3;

  std::array<AnalogIn*, 6> sensors;
  std::array<float, 6> white_level_;
  std::array<float, 6> black_level_;
  std::array<float, 6> filtered_norm_;
  float lpf_alpha_;
  int strobe_settle_us_;
  bool filter_initialized_;

  int read_strobed_raw_all(float *buff, int offs) noexcept;
public:
  lsens(PinName sens1, PinName sens2, PinName sens3, PinName sens4, PinName sens5, PinName sens6, PinName e1, PinName e2, PinName e3) noexcept;

  lsens(const lsens &) = delete;
  lsens operator=(const lsens &) = delete;
  lsens(const lsens &&) = delete;
  lsens &operator=(const lsens &&) = delete;
  

  float operator[](int sel) noexcept;
  float read(int sel) noexcept;
  int read_all(float *buff, int offs) noexcept;
  float normalize_reading(int sel, float raw_value) const noexcept;
  void set_calibration(int sel, float white_level, float black_level) noexcept;
  void set_lpf_alpha(float alpha) noexcept;
  void set_strobe_settle_us(int settle_us) noexcept;
  int read_processed_all(float *norm_filtered_buff, int offs) noexcept;
  void reset_filter() noexcept;
  void enable_power_group(int group = 0) noexcept;
  void disable_power_group(int group = 0) noexcept;
  void enable(int group = 0) noexcept { enable_power_group(group); }
  void disable(int group = 0) noexcept { disable_power_group(group); }

};

#endif
