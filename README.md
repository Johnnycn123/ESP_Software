<p align="center"><strong>UNIVERSITY OF MANCHESTER &nbsp; · &nbsp; EEEN21000 &nbsp; · &nbsp; 2025–26</strong></p>
<h1 align="center">Group 11 · Autonomous Line-Following Buggy</h1>
<p align="center">
  <strong>English</strong> &nbsp; / &nbsp; <a href="README.zh-CN.md">简体中文 · 曼大第 11 组自主循迹小车</a>
  &nbsp; · &nbsp; <a href="#control-loop">Control loop</a>
  &nbsp; · &nbsp; <a href="#track-tests">Track tests</a>
  &nbsp; · &nbsp; <a href="#build-and-run">Build and run</a>
</p>

We are **Group 11** from the Department of Electrical and Electronic Engineering at the University of Manchester. Our second-year **Embedded Systems Project** gave us 12 weeks to build a buggy that follows a white line up a ramp, turns 180° on a Bluetooth command and drives back along the same line. We designed the chassis, built the sensor board and wrote the C++ firmware in this repository.

<p align="center">
  <img src="doc/media/buggy.jpg" width="63%" alt="Group 11 buggy showing the stacked controller boards, rear drive wheel and green sensor PCB under the front deck">
  <img src="doc/media/home-track.jpg" width="33.3%" alt="The buggy on our black paper test circuit with a white tape centre line">
  <br>
  <sub>The assembled buggy and our home test circuit, laid out with 24 mm white tape on black paper.</sub>
</p>

## Control loop

Five sensors tell the buggy **where the line is**. A sixth sits ahead of them and gives the controller time to slow down as a bend approaches. The STM32 Nucleo-F401RE runs the race loop at a nominal **1 ms** interval and uses the measured elapsed time for control updates.

| Stage | What happens on the buggy | Firmware |
| --- | --- | --- |
| Sense | Calibrate and filter six TCRT5000 reflectance readings. Weight S1–S5 from −1 to +1, with S3 at zero. | [Sensors](src/lsens.cpp) · [Position](src/line_follower.cpp) |
| Steer | The outer PID turns lateral error into a difference between the left and right speed targets. The forward sensor S6 helps adjust speed and steering as the line bends. | [Race loop](src/main.cpp) · [Gains](include/tuning_config.hpp) |
| Drive | Two PI controllers compare encoder speeds with the targets and update each motor's 20 kHz PWM output. | [Motors](src/motor.cpp) · [Controller](include/pid_controller.hpp) |
| Return | On a lowercase `t`, the wheels turn in opposite directions. Encoder counts determine when to end the pivot. The buggy reacquires the return line before enabling its end-of-line stop. | [Turn sequence](src/turn_180.cpp) · [BLE parser](src/ble_parser.cpp) |

<details>
<summary><strong>View Group 11’s control diagram</strong></summary>

![S1–S5 feed the steering controller. S6 adjusts speed. Encoder feedback closes the wheel-speed loops, and the BLE turn routine can override normal tracking.](doc/media/control.png)

The diagram shows the main signal paths. In the final firmware, S6 also contributes a steering correction in [the race loop](src/main.cpp). It stays out of the five-sensor position estimate.

</details>

## Track tests

<p align="center">
  <img src="doc/media/heats-track.jpg" width="100%" alt="The official course with a raised wooden ramp, a descent and an S-bend marked by a narrow white line">
  <br>
  <sub>TD4 heats · The ramp and S-bend on the official course.</sub>
</p>

**Both official runs reached the turnaround zone.** The buggy climbed the ramp and followed the bends, but it missed the first turn command on both attempts. We recorded no official finish time. On an extra attempt, the buggy completed the pivot after accepting the command.

Two details changed how we would test the next version.

- **Line width.** Our tape was 24 mm wide. The course specification was 17 ± 3 mm. We observed about 1.0 m/s for much of the run with a 2.0 m/s base setting. We suspect the narrower line lowered sensor confidence and triggered frequent slowdowns. Logging confidence, S6 and speed scaling together would test that explanation.
- **Command handling.** The parser expects an exact lowercase `t` followed by a line ending. The missed turns showed why we need separate acknowledgements for command receipt and the start of physical rotation. The precise cause of the missed commands remains unconfirmed.

## Build and run

This project uses **Mbed CLI 1**, the GNU Arm toolchain and a **NUCLEO_F401RE**. The repository includes the QEI driver and pins external dependencies through `.lib` files. The original team environment used Python 3.11.9.

```bash
git clone https://github.com/Johnnycn123/ESP_Software.git
cd ESP_Software
mbed deploy
mbed compile -m NUCLEO_F401RE -t GCC_ARM
```

Check the [pin map](include/pins.hpp) against your wiring. The firmware image goes under `BUILD/NUCLEO_F401RE/GCC_ARM/`. Copy the generated `.bin` to the Nucleo USB drive and reset the board. For the first control check, keep the drive wheels clear of the bench.

### BLE quick reference

The firmware requests the device name `Group11`. The module UART runs at **9,600 baud** and the USB console at **115,200 baud**. End each command with CR or LF. Commands are case-sensitive.

| Command | Effect |
| --- | --- |
| `N` | Advances one state, like the joystick button. The sequence is idle → ready → running → idle. |
| `GO` | Starts a run from ready. |
| `t` | Requests the 180° pivot during a run. |
| `RV:0.4` | Sets the base speed to 0.4 m/s for a low-speed test. |
| `LOG:1` / `LOG:0` | Switches between full and short telemetry. |

**Further reading** · [Original setup and VS Code notes](doc/ORIGINAL_SETUP.md) · [Tuning guide](doc/TUNING_GUIDE.md) · [BLE commands](src/ble_parser.cpp)

The older guides describe additional test modes. The final build uses only `IDLE` and `RACE`, with ready and running phases inside `RACE`.
