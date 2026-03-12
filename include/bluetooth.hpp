#ifndef BLUETOOTH_HPP
#define BLUETOOTH_HPP

#include "mbed.h"

/**
 * Task 6: Microcontroller response to a BLE command.
 * Following the specific pinout from HM10 - Notes.pdf:
 * PA_11 (TX) -> RXD, PA_12 (RX) -> TXD
 */
// Handle incoming BLE commands from the HM‑10 module.  The
// generic logic is simply to read a byte and set the supplied LED
// accordingly, optionally inverting the state if the hardware wiring
// is backwards (as is the case for `status_led` on the project board).
//
// `invert` defaults to false so that existing callers remain
// unaffected; callers that need the inverted behaviour (main.cpp prior
// to the refactor) can pass true.
void handle_ble_task(BufferedSerial &ble, DigitalOut &led, bool invert=false) {
    char c;

    // only act when data is actually available
    if (ble.readable()) {
        if (ble.read(&c, 1) > 0) {
            bool turn_on = (c == '1');
            if (invert) {
                turn_on = !turn_on;
            }

            led = turn_on ? 1 : 0;

            // feedback to terminal as confirmation
            const char* response = "Command Received\r\n";
            ble.write(response, strlen(response));
        }
    }
}

#endif