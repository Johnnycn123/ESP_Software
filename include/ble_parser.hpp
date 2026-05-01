#ifndef BLE_PARSER_HPP
#define BLE_PARSER_HPP

#include "mbed.h"
#include "tuning_config.hpp"

/** Defined in main.cpp (USB + BLE logging). */
extern void dual_printf(const char* format, ...);

class BleParser {
public:
  BleParser(BufferedSerial& bt, tuning::RuntimeTuning& tuning, volatile bool& go_req, volatile bool& turn_req,
            volatile bool& next_req)
      : bt_(bt),
        tuning_(tuning),
        go_req_(go_req),
        turn_req_(turn_req),
        next_req_(next_req),
        rx_idx_(0) {}

  void process();

private:
  BufferedSerial& bt_;
  tuning::RuntimeTuning& tuning_;
  volatile bool& go_req_;
  volatile bool& turn_req_;
  volatile bool& next_req_;
  char rx_buffer_[64];
  int rx_idx_;
};

#endif  // BLE_PARSER_HPP
