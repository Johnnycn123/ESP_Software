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
        } else if (strcmp(rx_buffer_, "TURN") == 0) {
          turn_req_ = true;
          dual_printf("\r\n[BLE] TURN received.\n");
        } else if (rx_idx_ >= 4 && rx_buffer_[2] == ':') {
          float val = static_cast<float>(atof(&rx_buffer_[3]));

          if (std::isfinite(val) && val >= 0.0f && val < 50.0f) {
            if (rx_buffer_[0] == 'I') {
              if (rx_buffer_[1] == 'P') {
                m1_pid_.set_kp(val);
                m2_pid_.set_kp(val);
                dual_printf("\r\n[BLE] INNER Kp Update: %.2f\n", val);
              } else if (rx_buffer_[1] == 'I') {
                m1_pid_.set_ki(val);
                m2_pid_.set_ki(val);
                dual_printf("\r\n[BLE] INNER Ki Update: %.2f\n", val);
              } else if (rx_buffer_[1] == 'D') {
                m1_pid_.set_kd(val);
                m2_pid_.set_kd(val);
                dual_printf("\r\n[BLE] INNER Kd Update: %.2f\n", val);
              }
            } else if (rx_buffer_[0] == 'O') {
              if (rx_buffer_[1] == 'P') {
                line_pid_.set_kp(val);
                dual_printf("\r\n[BLE] OUTER Kp Update: %.2f\n", val);
              } else if (rx_buffer_[1] == 'I') {
                line_pid_.set_ki(val);
                dual_printf("\r\n[BLE] OUTER Ki Update: %.2f\n", val);
              } else if (rx_buffer_[1] == 'D') {
                line_pid_.set_kd(val);
                dual_printf("\r\n[BLE] OUTER Kd Update: %.2f\n", val);
              }
            } else if (rx_buffer_[0] == 'R' && rx_buffer_[1] == 'V') {
              race_v_base_ = val;
              if (race_v_base_ > 1.2f) {
                race_v_base_ = 1.2f;
              }
              dual_printf("\r\n[BLE] RACE SPEED set to: %.2f m/s\n", race_v_base_);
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
