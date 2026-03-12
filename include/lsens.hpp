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
public:
  lsens(PinName sens1, PinName sens2, PinName sens3, PinName sens4, PinName sens5, PinName sens6, PinName e1, PinName e2, PinName e3) noexcept;

  lsens(const lsens &) = delete;
  lsens operator=(const lsens &) = delete;
  lsens(const lsens &&) = delete;
  lsens &operator=(const lsens &&) = delete;
  

  float operator[](int sel) noexcept;
  float read(int sel) noexcept;
  int read_all(float *buff, int offs) noexcept;
  void enable(int sel = 0) noexcept;
  void disable(int sel = 0) noexcept;

};

#endif
