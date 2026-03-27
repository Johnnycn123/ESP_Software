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
    BleParser(BufferedSerial& bt, PIDController& m1, PIDController& m2)
        : bt_(bt), m1_pid_(m1), m2_pid_(m2), rx_idx_(0) {}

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
                            // --- Channel O: Outer Loop (Line Following PID - Reserved) ---
                            else if (rx_buffer_[0] == 'O') {
                                dual_printf("\r\n[BLE] Outer Loop CMD: %c%c:%.2f (Ready for Task 3)\n", 
                                            rx_buffer_[0], rx_buffer_[1], val);
                                // Future extension: e.g., line_pid.set_kp(val);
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
            } else if (rx_idx_ < sizeof(rx_buffer_) - 1) {
                rx_buffer_[rx_idx_++] = c; 
            }
        }
    }

private:
    BufferedSerial& bt_;
    PIDController& m1_pid_;
    PIDController& m2_pid_;
    char rx_buffer_[64];
    int rx_idx_;
};

#endif // BLE_PARSER_HPP
