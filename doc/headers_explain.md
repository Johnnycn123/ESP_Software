# Header Files Explanation

This document summarizes the purpose and key behavior of project-specific headers under `include/`.

## 1. `pid_controller.hpp`

`PIDController` is the reusable closed-loop controller used by:
- inner wheel-speed loops (`m1_pid`, `m2_pid`)
- outer line-steering loop (`line_pid`)

### Key design points
- **True-dt update**: `update(target, actual, dt)` always uses measured `dt` from `Timer`.
- **Output limiting**: command is clamped to `[out_min, out_max]`.
- **Anti-windup**:
  - integral candidate is clamped by `integral_limit` (or fallback `1/Ki`),
  - conditional integration avoids accumulating integral when output is saturated in the same error direction.
- **Derivative protection**: derivative term is limited by `derivative_limit`.
- **Safe retuning**: `set_kp/set_ki/set_kd` reset controller state to avoid transients after BLE tuning.

## 2. `ble_parser.hpp`

`BleParser` consumes BLE UART input (HM-10) in non-blocking style and maps commands to shared control variables.

### Supported commands (current implementation)
- **State/mode**
  - `GO` -> start race when system is in `RACE READY`
  - `N` -> request next state (same effect path as joystick flag)
  - `TURN` -> trigger encoder-based in-place turnaround during race
- **Inner-loop PID**
  - `IP:x.x`, `II:x.x`, `ID:x.x`
- **Outer-loop PID**
  - `OP:x.x`, `OI:x.x`, `OD:x.x`
- **Race base speed**
  - `RV:x.x` (clamped in parser to `<= 1.2`)

### Parser behavior
- character-by-character accumulation into a fixed buffer
- command execution on newline (`\n`) or carriage return (`\r`)
- numeric command guard: finite and within `[0, 50)`
- no blocking waits in `process()`, so the control loop is not stalled

## 3. `line_follower.hpp`

`LineFollower` encapsulates line-state estimation and steering policy, using a separate PID instance for correction generation.

### Inputs and outputs
- Input: processed 6-channel sensor array from `lsens`
- Output (`LineFollowOutput`):
  - `line_pos`, `steer`, `confidence`
  - `state` in `{TRACKING, PRE_LOST, LOST, RECOVERING}`
  - `last_seen_side`, `look_ahead_hit`

### Behavior summary
- uses configurable weights and validity mask (currently front control uses S2/S3/S4)
- degrades control smoothly through `TRACKING -> PRE_LOST -> LOST`
- uses S6 look-ahead threshold to enter `RECOVERING`
- applies deadband and PID reset around center crossing to reduce hunting
- alternates sweep direction in prolonged `LOST` state to avoid one-way circling

## 4. `lsens.hpp`

`lsens` is the line-sensor abstraction layer.

### Functions
- raw access: `read()`, `read_all()`
- calibrated normalized output: `read_processed_all()`
- per-channel calibration: `set_calibration(white, black)` with swapped-input auto-correct
- low-pass filtering: configurable `lpf_alpha`, plus `reset_filter()`

## 5. Header-only Notes

`pid_controller.hpp` and `ble_parser.hpp` currently contain method definitions inline in the header.

- this works with the current build layout
- if these headers are included by many translation units, consider moving implementations to `.cpp` files (or marking suitable methods `inline`) to keep link behavior predictable and compile time lower

## 6. Why `Printy` is not used in control path

`Printy` still exists in `include/printy.hpp` + `src/printy.cpp`, but `main.cpp` uses `dual_printf` for runtime telemetry:

1. one formatter writes to both USB serial and BLE
2. BLE writes are guarded by `bt.writable()` to avoid blocking
3. serial output is protected by a mutex to reduce interleaved corruption
4. smaller and simpler formatting path (`vsnprintf`) is easier to reason about in real-time control loops