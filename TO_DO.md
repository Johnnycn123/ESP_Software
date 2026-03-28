# TO-DO

## Current Control Status

### 1. Basic Sensor PID Logic
The current sensor PID implementation is a **foundational placeholder**. It uses a single outer-loop PID for line following.

**Line Position Calculation**:
The "error" for the PID is derived from a weighted sum of the IR sensors (0-4):
$$Position = \frac{S_0 \cdot (-2) + S_1 \cdot (-1) + S_2 \cdot 0 + S_3 \cdot 1 + S_4 \cdot 2}{\sum_{i=0}^{4} S_i}$$
This maps the line position to a relative range of roughly $[-2.0, 2.0]$.

**Outer-Loop PID Logic**:
- The target for the outer-loop PID is always $0.0f$ (center).
- The PID computes a `steer_correction` based on the calculated $Position$.
- To prevent oscillation when crossing the center, the integral term is **reset** whenever the sign of the line position flips.

**Kinematics Formula**:
The robot uses a differential drive kinematic model to translate steering correction into wheel speeds:
- **Left Wheel Target**: $v_{left} = v_{base} - correction$
- **Right Wheel Target**: $v_{right} = v_{base} + correction$

### 2. Sensor 6 Status
**Sensor 6** (the top sensor) is currently **not used** for control logic. It is excluded because the current PCB is not yet finalized. It only appears in telemetry for debugging.

## TO-DO for Development
- [ ] **Develop Advanced Control Logic**: The current weighted-sum + single PID is very sensitive. Future developers should implement more robust algorithms (e.g., pure pursuit, more advanced PD/PID tuning, or sensor fusion).
- [ ] **Integrate Sensor 6**: Once the PCB is ready and tested, integrate the 6th sensor into the position calculation or use it for any other check/validation.
- [ ] **Adaptive Velocity**: Implement logic to slow down the base velocity (`v_base`) during sharp turns (detected by high `steer_correction` or high `Position` values).
- [ ] **Lost-Line Recovery**: Implement a more advanced state machine for when the robot loses the line (e.g., spinning in the last known direction).

