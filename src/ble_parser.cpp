#include "ble_parser.hpp"

#include <cmath>
#include <cstdlib>
#include <cstring>

void BleParser::process() {
  while (bt_.readable()) {
    char c;
    bt_.read(&c, 1);

    if (c == '\n' || c == '\r') {
      if (rx_idx_ > 0) {
        rx_buffer_[rx_idx_] = '\0';

        if (strcmp(rx_buffer_, "GO") == 0) {
          go_req_ = true;
          dual_printf("\r\n[BLE] GO received.\n");
        } else if (strcmp(rx_buffer_, "N") == 0) {
          next_req_ = true;
          dual_printf("\r\n[BLE] NEXT state request received.\n");
        } else if (strcmp(rx_buffer_, "t") == 0) {
          turn_req_ = true;
          dual_printf("\r\n[BLE] t received: immediate 180 turn.\n");
        } else if (strcmp(rx_buffer_, "LOG:1") == 0 || strcmp(rx_buffer_, "LOG:0") == 0) {
          tuning_.serial_verbose_enabled = (rx_buffer_[4] == '1');
          dual_printf("\r\n[BLE] Serial log: %s\n",
                      tuning_.serial_verbose_enabled ? "FULL" : "SHORT");
        } else if (rx_idx_ >= 4 && rx_buffer_[2] == ':') {
          float val = static_cast<float>(atof(&rx_buffer_[3]));

          if (std::isfinite(val) && val >= 0.0f && val < 50.0f) {
            if (rx_buffer_[0] == 'I') {
              if (rx_buffer_[1] == 'P') {
                tuning_.left_speed_gains.kp = val;
                tuning_.right_speed_gains.kp = val;
                tuning_.speed_gains_dirty = true;
                dual_printf("\r\n[BLE] INNER Kp Update: %.2f\n", val);
              } else if (rx_buffer_[1] == 'I') {
                tuning_.left_speed_gains.ki = val;
                tuning_.right_speed_gains.ki = val;
                tuning_.speed_gains_dirty = true;
                dual_printf("\r\n[BLE] INNER Ki Update: %.2f\n", val);
              } else if (rx_buffer_[1] == 'D') {
                tuning_.left_speed_gains.kd = val;
                tuning_.right_speed_gains.kd = val;
                tuning_.speed_gains_dirty = true;
                dual_printf("\r\n[BLE] INNER Kd Update: %.2f\n", val);
              }
            } else if (rx_buffer_[0] == 'O') {
              if (rx_buffer_[1] == 'P') {
                tuning_.line_gains.kp = val;
                tuning_.line_gains_dirty = true;
                dual_printf("\r\n[BLE] OUTER Kp Update: %.2f\n", val);
              } else if (rx_buffer_[1] == 'I') {
                tuning_.line_gains.ki = val;
                tuning_.line_gains_dirty = true;
                dual_printf("\r\n[BLE] OUTER Ki Update: %.2f\n", val);
              } else if (rx_buffer_[1] == 'D') {
                tuning_.line_gains.kd = val;
                tuning_.line_gains_dirty = true;
                dual_printf("\r\n[BLE] OUTER Kd Update: %.2f\n", val);
              }
            } else if (rx_buffer_[0] == 'R' && rx_buffer_[1] == 'V') {
              tuning_.race_base_speed = val;
              if (tuning_.race_base_speed > tuning::kMaxSpeed) {
                tuning_.race_base_speed = tuning::kMaxSpeed;
              }
              dual_printf("\r\n[BLE] RACE SPEED set to: %.2f m/s\n", tuning_.race_base_speed);
            } else if (rx_buffer_[0] == 'L' && rx_buffer_[1] == 'G') {
              tuning_.load_governor_enabled = (val >= 0.5f);
              dual_printf("\r\n[BLE] LOAD governor: %s\n",
                          tuning_.load_governor_enabled ? "ON" : "OFF");
            } else if (rx_buffer_[0] == 'T' && (rx_buffer_[1] == '1' || rx_buffer_[1] == '2')) {
              // Per-motor PWM trim (0.50 .. 1.20). Values outside this band
              // are most likely typos and would either disable the motor or
              // overcommand it; reject them.
              if (val >= 0.50f && val <= 1.20f) {
                if (rx_buffer_[1] == '1') {
                  tuning_.motor1_trim = val;
                  dual_printf("\r\n[BLE] MOTOR1 trim set to: %.3f\n", val);
                } else {
                  tuning_.motor2_trim = val;
                  dual_printf("\r\n[BLE] MOTOR2 trim set to: %.3f\n", val);
                }
              } else {
                dual_printf("\r\n[BLE] Error: trim out of range (0.50..1.20)!\n");
              }
            }
          } else {
            dual_printf("\r\n[BLE] Error: Invalid PID value!\n");
          }
        } else {
          dual_printf("\r\n[BLE] Error: Unknown Command Format!\n");
        }

        rx_idx_ = 0;
      }
    } else if (rx_idx_ < static_cast<int>(sizeof(rx_buffer_) - 1)) {
      rx_buffer_[rx_idx_++] = c;
    }
  }
}
