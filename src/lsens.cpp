#include "lsens.hpp"
#include <math.h>
#include <algorithm>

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
  int i = 0;
  for (const auto& sensor : sensors) {
    buff[(i++) + offs] = sensor->read();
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

int lsens::read_processed_all(float *norm_filtered_buff, int offs) noexcept {
  if (NULL == norm_filtered_buff) {
    printf("\r[ERROR]: Null input buffer for processed sensor read\n");
    return -1;
  }
  for (int i = 0; i < 6; ++i) {
    const float raw = sensors[i]->read();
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














