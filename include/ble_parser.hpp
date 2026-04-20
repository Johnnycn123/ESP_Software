#ifndef BLE_PARSER_HPP
#define BLE_PARSER_HPP

#include "mbed.h"
#include "pid_controller.hpp"

/** Defined in main.cpp (USB + BLE logging). */
extern void dual_printf(const char* format, ...);

class BleParser {
public:
  BleParser(BufferedSerial& bt, PIDController& m1, PIDController& m2, PIDController& line, float& race_v_base,
            volatile bool& go_req, volatile bool& turn_req, volatile bool& next_req)
      : bt_(bt),
        m1_pid_(m1),
        m2_pid_(m2),
        line_pid_(line),
        race_v_base_(race_v_base),
        go_req_(go_req),
        turn_req_(turn_req),
        next_req_(next_req),
        rx_idx_(0) {}

  void process();

private:
  BufferedSerial& bt_;
  PIDController& m1_pid_;
  PIDController& m2_pid_;
  PIDController& line_pid_;
  float& race_v_base_;
  volatile bool& go_req_;
  volatile bool& turn_req_;
  volatile bool& next_req_;
  char rx_buffer_[64];
  int rx_idx_;
};

#endif  // BLE_PARSER_HPP
