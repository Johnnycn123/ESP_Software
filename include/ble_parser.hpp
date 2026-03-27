#ifndef BLE_PARSER_HPP
#define BLE_PARSER_HPP

#include "mbed.h"
#include "pid_controller.hpp"
#include <stdlib.h>

/**
 * Extern function declaration: tells the compiler that "dual_printf" is defined
 * in another source file (main.cpp).
 */
extern void dual_printf(const char* format, ...);

class BleParser {
public:
    /**
     * Constructor: Receives references to the serial port and left/right PID controllers.
     * Uses Dependency Injection to decouple the parser from hardware specifics.
     */
    BleParser(BufferedSerial& bt, PIDController& m1, PIDController& m2, PIDController& line, float& race_v_base)
        : bt_(bt), m1_pid_(m1), m2_pid_(m2), line_pid_(line), race_v_base_(race_v_base), rx_idx_(0) {}

    /**
     * Core parsing function: Non-blocking reading and command routing.
     * Handles PID tuning for inner loop and reserves prefix for outer loop.
     */
    void process() {
        while (bt_.readable()) {
            char c;
            bt_.read(&c, 1);
            
            if (c == '\n' || c == '\r') {
                if (rx_idx_ > 0) {
                    rx_buffer_[rx_idx_] = '\0'; 
                    
                    // Length defense: expect format like "IP:1.5" (min 4 chars, ':' at index 2)
                    if (rx_idx_ >= 4 && rx_buffer_[2] == ':') {
                        float val = atof(&rx_buffer_[3]); 
                        
                        if (std::isfinite(val) && val >= 0.0f && val < 50.0f) {
                            // --- Channel I: Inner Loop (Motor Speed Control) ---
                            if (rx_buffer_[0] == 'I') {
                                if (rx_buffer_[1] == 'P') { 
                                    m1_pid_.set_kp(val); m2_pid_.set_kp(val); 
                                    dual_printf("\r\n[BLE] INNER Kp Update: %.2f\n", val);
                                } else if (rx_buffer_[1] == 'I') { 
                                    m1_pid_.set_ki(val); m2_pid_.set_ki(val); 
                                    dual_printf("\r\n[BLE] INNER Ki Update: %.2f\n", val);
                                } else if (rx_buffer_[1] == 'D') { 
                                    m1_pid_.set_kd(val); m2_pid_.set_kd(val); 
                                    dual_printf("\r\n[BLE] INNER Kd Update: %.2f\n", val);
                                }
                            } 
                            // --- Channel O: Outer Loop (Line Following PID) ---
                            else if (rx_buffer_[0] == 'O') {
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
                            }
                            // --- Channel R: Race Config ---
                            else if (rx_buffer_[0] == 'R' && rx_buffer_[1] == 'V') {
                                race_v_base_ = val;
                                // Add limit protection to prevent accidentally setting it too fast
                                if (race_v_base_ > 1.2f) race_v_base_ = 1.2f; 
                                dual_printf("\r\n[BLE] RACE SPEED set to: %.2f m/s\n", race_v_base_);
                            }
                        } else {
                            dual_printf("\r\n[BLE] Error: Invalid PID value!\n");
                        }
                    } else {
                        dual_printf("\r\n[BLE] Error: Unknown Command Format!\n");
                    }
                    // Note: LED functionality has been removed in this version.
                    
                    rx_idx_ = 0; 
                }
            } else if (rx_idx_ < (int)(sizeof(rx_buffer_) - 1)) {
                rx_buffer_[rx_idx_++] = c; 
            }
        }
    }

private:
    BufferedSerial& bt_;
    PIDController& m1_pid_;
    PIDController& m2_pid_;
    PIDController& line_pid_;
    float& race_v_base_;
    char rx_buffer_[64];
    int rx_idx_;
};

#endif // BLE_PARSER_HPP
