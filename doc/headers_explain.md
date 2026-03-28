# Header Files Explanation

This document explains the logic and design choices for the custom headers in the ESP Software project.

## 1. `pid_controller.hpp`
The `PIDController` class provides a standard Proportional-Integral-Derivative control algorithm designed for real-time systems.

### How it Works:
- **True-DT Integration**: Unlike simple loop-count based PIDs, this implementation uses an `actual_dt` (time difference) parameter in its `update()` method. This ensures consistent control performance even if the main loop frequency fluctuates.
- **Integral Anti-Windup**: To prevent the "integral windup" (where the error accumulates indefinitely during a stall), it includes a clamping mechanism:
  $$I_{limit} = \frac{1.0}{K_i}$$
  The integral state is clamped to $\pm I_{limit}$, ensuring the integral term contribution does not exceed the actuator's physical limit.
- **Dynamic Tuning**: Provides public methods (`set_kp`, etc.) that reset the internal state (integral/previous error) when parameters are changed to prevent sudden jumps in output.

## 2. `ble_parser.hpp`
The `BleParser` class handles incoming Bluetooth commands from the HM-10 module.

### How it Works:
- **Non-Blocking Logic**: It processes characters one by one using `bt.readable()` and `bt.read()`. This prevents the serial parser from stalling the time-critical control loop in `main.cpp`.
- **Dependency Injection**: The parser does not "own" the PID controllers. Instead, it receives references to them (and `race_v_base`) via its constructor. This allows the parser to modify system parameters directly without tight coupling.
- **Command Routing**: It uses a simple prefix-based protocol:
    - `I`: Inner Loop (Motor Speed) tuning.
    - `O`: Outer Loop (Line Following) tuning.
    - `R`: Race configuration.

## 3. Implementation Notes (Header-Only)
Both `pid_controller.hpp` and `ble_parser.hpp` are implemented as **header-only** (definitions are inside the `.hpp` file).

### Why and What to Watch Out For:
- **Single Translation Unit**: In this project, these headers are only included in `main.cpp`.
- **Multiple Definition Warning**: If these headers were included in multiple `.cpp` files, the linker would throw "multiple definition" errors because the functions are not marked `inline`. 
- **Recommendation**: As the project grows, these should be split into `.hpp` (declarations) and `.cpp` (implementations) to allow multiple inclusions and faster incremental compilation.

## 4. Why `Printy` is Disabled
The `Printy` class (found in `include/printy.hpp`) is currently commented out in `main.cpp` for several reasons:

1. **Dual-Serial Requirement**: The robot needs to output telemetry to both the USB Serial (PC) and the Bluetooth Serial (App) simultaneously. `Printy` was designed for a single serial port.
2. **Thread Safety**: The system now uses `dual_printf`, which uses a `Mutex` to ensure that interleaved prints from different logic blocks don't corrupt each other. `Printy` lacks this synchronization.
3. **Non-Blocking BLE**: `dual_printf` includes logic to check `bt.writable()` before writing to Bluetooth, preventing the code from blocking if the Bluetooth buffer is full. `Printy`'s standard stream-like approach might block.
4. **Binary Size**: `Printy` relies on heavy C++ headers like `<sstream>` and `<string>`, which consume significant Flash memory on the STM32F401RE compared to the lightweight `vsnprintf` approach.