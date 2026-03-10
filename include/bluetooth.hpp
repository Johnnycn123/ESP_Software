#ifndef BLUETOOTH_HPP
#define BLUETOOTH_HPP

#include "mbed.h"

/**
 * Task 6: Microcontroller response to a BLE command.
 * Following the specific pinout from HM10 - Notes.pdf:
 * PA_11 (TX) -> RXD, PA_12 (RX) -> TXD
 */
void handle_ble_task(BufferedSerial &ble, DigitalOut &led) {
    char c;

    // Check if a command is coming from the terminal via HM-10
    if (ble.readable()) {
        ble.read(&c, 1); // Read the character sent from the terminal
        
        // Task 6 Logic: The MCU acts upon the received command
        if (c == '1') {
            led = 1;  // Command '1' turns LED ON
        } else if (c == '0') {
            led = 0;  // Command '0' turns LED OFF
        }
        
        //Feedback to terminal as a confirmation
        const char* response = "Command Received\r\n";
        ble.write(response, strlen(response));
    }
}

#endif