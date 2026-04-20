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
  - `N` -> sets `task_switch_req` (same path as joystick debounced press)
  - `TURN` -> sets `race_turn_req` (consumed by `Turn180Controller` during `RACE RUN`)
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

`LineFollower` estimates line position and steering from the front IR array, using a dedicated outer `PIDController`.

### Inputs and outputs
- Input: processed 6-channel sensor array from `lsens` (index 5 unused in control)
- Output (`LineFollowOutput`):
  - `line_pos`, `steer`, `confidence`, `last_seen_side`

### Behavior summary
- configurable weights and validity mask (front control: **S2/S3/S4** in default `main` config)
- if `confidence < track_threshold`: `steer = 0`, outer PID reset (no lost-line sweep)
- center deadband zeros steer and resets outer PID to limit hunting
- `get_config()` returns the active config copy (used e.g. by `Turn180Controller` line-align exit checks)

## 4. `turn_180.hpp`

`Turn180Controller` implements the BLE `TURN` state machine during `RACE RUN`: calm, encoder turn, calm, closed-loop line-align, calm, then hand back to `main`.

- Depends on `Motor`, `PIDController` (line + inner), `LineFollower`, `lsensor`, and `race_turn_req`.
- Implementation: `src/turn_180.cpp`.

## 5. `lsens.hpp`

`lsens` is the line-sensor abstraction layer.

### Functions
- raw access: `read()`, `read_all()`
- calibrated normalized output: `read_processed_all()`
- per-channel calibration: `set_calibration(white, black)` with swapped-input auto-correct
- low-pass filtering: configurable `lpf_alpha`, plus `reset_filter()`

## 6. Header-only Notes

`pid_controller.hpp` and `ble_parser.hpp` currently contain method definitions inline in the header.

- this works with the current build layout
- if these headers are included by many translation units, consider moving implementations to `.cpp` files (or marking suitable methods `inline`) to keep link behavior predictable and compile time lower

## 7. Why `Printy` is not used in control path

`Printy` still exists in `include/printy.hpp` + `src/printy.cpp`, but `main.cpp` uses `dual_printf` for runtime telemetry:

1. one formatter writes to both USB serial and BLE
2. BLE writes are guarded by `bt.writable()` to avoid blocking
3. serial output is protected by a mutex to reduce interleaved corruption
4. smaller and simpler formatting path (`vsnprintf`) is easier to reason about in real-time control loops
