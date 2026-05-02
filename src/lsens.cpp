#include "lsens.hpp"
#include <math.h>
#include <algorithm>

namespace {
constexpr int kStrobeGroupCount = 3;
constexpr int kSensorsPerStrobeGroup = 2;

// Hardware groups:
//   EN1 -> S1/S5, EN2 -> S2/S4, EN3 -> S3/S6.
// Opposite/center-lookahead pairs are strobed together to minimize adjacent
// emitter crosstalk while still producing a full six-sensor frame each loop.
constexpr int kStrobeGroups[kStrobeGroupCount] = {1, 2, 3};
constexpr int kStrobeSensors[kStrobeGroupCount][kSensorsPerStrobeGroup] = {
    {0, 4},
    {1, 3},
    {2, 5},
};
}  // namespace

lsens::lsens(PinName sens1, PinName sens2, PinName sens3, PinName sens4, PinName sens5, PinName sens6, PinName e1, PinName e2, PinName e3) :
  s1(sens1),
  s2(sens2),
  s3(sens3),
  s4(sens4),
  s5(sens5),
  s6(sens6), 
  en1(e1),
  en2(e2),
  en3(e3)
  {
  sensors = {&s1, &s2, &s3, &s4, &s5, &s6}; 
  white_level_.fill(0.1f);
  black_level_.fill(0.9f);
  filtered_norm_.fill(0.0f);
  lpf_alpha_ = 0.35f;
  strobe_settle_us_ = 120;
  filter_initialized_ = false;
}

float lsens::read(int sel) noexcept {
  return (sel >= 0 && sel < 6) ? sensors[sel]->read() : -INFINITY;
}

float lsens::operator[](int sel) noexcept {
  return read(sel);
}

void lsens::enable_power_group(int group) noexcept {
  switch (group) {
    case 0:
      en1.write(1);
      en2.write(1);
      en3.write(1);
    break;
    
    case 1:
      en1.write(1);  
    break;
      
    case 2:
      en2.write(1);  
    break;
      
    case 3:
      en3.write(1);  
    break;
    
    default:
    break;    
  }
  return;
}

void lsens::disable_power_group(int group) noexcept {
  switch (group) {
    case 0:
      en1.write(0);
      en2.write(0);
      en3.write(0);
    break;
    
    case 1:
      en1.write(0);  
    break;
      
    case 2:
      en2.write(0);  
    break;
      
    case 3:
      en3.write(0);  
    break;
    
    default:
    break;    
  }
  return;
}

int lsens::read_all(float *buff, int offs) noexcept {
  if (NULL == buff) {
    printf("\r[ERROR]: Null input buffer for sensor read\n");
    return -1;
  }
  enable_power_group(0);
  for (int i = 0; i < 6; ++i) {
    buff[offs + i] = sensors[i]->read();
  }
  return 0;
}

float lsens::normalize_reading(int sel, float raw_value) const noexcept {
  if (sel < 0 || sel >= 6) {
    return 0.0f;
  }
  const float w = white_level_[sel]; // white line reflectance, typically higher for TCRT5000
  const float b = black_level_[sel]; // black track reflectance, typically lower
  const float span = w - b;
  if (fabs(span) < 1e-6f) {
    return 0.0f;
  }
  // Normalize as: black -> 0.0, white -> 1.0
  float norm = (raw_value - b) / span;
  if (norm < 0.0f) norm = 0.0f;
  if (norm > 1.0f) norm = 1.0f;
  return norm;
}

void lsens::set_calibration(int sel, float white_level, float black_level) noexcept {
  if (sel < 0 || sel >= 6) {
    return;
  }
  if (white_level > black_level) {
    white_level_[sel] = white_level;
    black_level_[sel] = black_level;
  } else {
    // Auto-correct swapped input.
    white_level_[sel] = black_level;
    black_level_[sel] = white_level;
  }
}

void lsens::set_lpf_alpha(float alpha) noexcept {
  if (alpha < 0.0f) alpha = 0.0f;
  if (alpha > 1.0f) alpha = 1.0f;
  lpf_alpha_ = alpha;
}

void lsens::set_strobe_settle_us(int settle_us) noexcept {
  if (settle_us < 0) settle_us = 0;
  if (settle_us > 500) settle_us = 500;
  strobe_settle_us_ = settle_us;
}

int lsens::read_strobed_raw_all(float *buff, int offs) noexcept {
  disable_power_group(0);

  for (int group_idx = 0; group_idx < kStrobeGroupCount; ++group_idx) {
    const int group = kStrobeGroups[group_idx];
    enable_power_group(group);
    if (strobe_settle_us_ > 0) {
      wait_us(strobe_settle_us_);
    }

    // First pass primes the ADC sample-and-hold after the emitter transition.
    for (int j = 0; j < kSensorsPerStrobeGroup; ++j) {
      const int sensor_idx = kStrobeSensors[group_idx][j];
      (void)sensors[sensor_idx]->read();
    }
    for (int j = 0; j < kSensorsPerStrobeGroup; ++j) {
      const int sensor_idx = kStrobeSensors[group_idx][j];
      buff[offs + sensor_idx] = sensors[sensor_idx]->read();
    }

    disable_power_group(group);
  }

  disable_power_group(0);
  return 0;
}

int lsens::read_processed_all(float *norm_filtered_buff, int offs) noexcept {
  if (NULL == norm_filtered_buff) {
    printf("\r[ERROR]: Null input buffer for processed sensor read\n");
    return -1;
  }
  float raw_values[6] = {0};
  read_all(raw_values, 0);
  for (int i = 0; i < 6; ++i) {
    const float raw = raw_values[i];
    const float norm = normalize_reading(i, raw);
    if (!filter_initialized_) {
      filtered_norm_[i] = norm;
    } else {
      filtered_norm_[i] += lpf_alpha_ * (norm - filtered_norm_[i]);
    }
    norm_filtered_buff[i + offs] = filtered_norm_[i];
  }
  filter_initialized_ = true;
  return 0;
}

void lsens::reset_filter() noexcept {
  filtered_norm_.fill(0.0f);
  filter_initialized_ = false;
}














