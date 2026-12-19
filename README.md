# Romi Autonomous Navigation

MicroPython firmware for an autonomous differential-drive Romi robot developed for ME 4305. The robot uses a 13-channel line sensor, wheel encoders, a BNO055 inertial measurement unit (IMU), and bump switches to navigate a course. A cooperative scheduler coordinates mission logic, motor control, and input handling.

**Team:** Lucas Kasper and Noah Malak  
**Portfolio:** [Project design, diagrams, and run videos](https://lkasper04.github.io/ME-4305-Term-Project/)

## Hardware and software requirements

- A compatible STM32 board running MicroPython with the `pyb` and `ulab` modules.
- A differential-drive Romi platform with two motors and quadrature encoders, motor drivers, a 13-channel line sensor, a BNO055 IMU, bump switches, and a user button.
- The ME 4305 cooperative scheduling library: `cotask.py` must be available on the board. `task_share.py` provides the queue used by the project.
- A USB connection and serial terminal or MicroPython development environment for file transfer, calibration prompts, and diagnostic output.

The project-specific pin assignments and timer configuration are in `main.py` and `boot.py`. These settings are specific to the team's hardware and must be checked before running the code on another setup.

## Repository contents

| File or folder | Purpose |
| --- | --- |
| `main.py` | Configures hardware, shared values, calibration, and scheduled tasks. |
| `boot.py` | Initializes motor sleep and PWM pins low at startup. |
| `task_mastermind.py` | Implements the mission state machine and navigation behaviors. |
| `taskmotor.py` | Runs the individual wheel motor control tasks. |
| `closedloop.py` | Implements the discrete PI controller. |
| `motorobserver.py` | Estimates motor states using a discrete observer. |
| `motordriver.py`, `encoder.py` | Interface with the motor drivers and encoders. |
| `linesensor.py`, `line_calibration.py` | Read and calibrate the line-sensor array. |
| `BNO055.py` | Interfaces with the IMU and its calibration data. |
| `taskswitch.py`, `task_button.py` | Handle bump-switch events and the user button. |
| `task_share.py` | Provides the shared queue used for bump events. |
| `index.md`, `_config.yml` | Portfolio content and GitHub Pages configuration. |
| `assets/main.scss` | Customizes the Minima theme, including page layout and code formatting; Jekyll compiles it to CSS. |
| `assets/` | Contains the stylesheet, images, diagrams, and run videos used by the portfolio. |

The cooperative scheduler (`cotask.py`) and shared-data support (`task_share.py`) are part of the ME 4305 course library; they were not authored by the project team. `cotask.py` is not included in the available project copy and must be obtained separately.

## Setup and operation

1. Install a compatible MicroPython build on the STM32 board. Confirm that the required `pyb` and `ulab` APIs are available.
2. Copy the Python modules needed by the firmware to the board, preserving their filenames. Add `cotask.py` from the ME 4305 library if it is not already installed.
3. Check the motor, encoder, line-sensor, IMU, switch, and button connections against the pin and timer assignments in `main.py` and `boot.py`.
4. Connect a serial terminal and start `main.py`, or reset the board if it is configured to run `main.py` automatically. Keep the robot supported while checking motor direction and startup behavior.
5. If `line_calibration.json` cannot be loaded, follow the serial prompts to place the line sensors over black and white surfaces. The program saves the readings to that file. If `BNO_calibration.json` cannot be loaded, follow the IMU calibration procedure and save the resulting profile. Existing calibration files are specific to the hardware and setup.
6. Place the robot at the intended start location and press the blue user button to activate the mission.
7. To stop the scheduler from the serial terminal, use `Ctrl+C`. The main loop disables the motor drivers and prints the task profile when it catches the interruption.

**Startup note:** In the available `main.py`, both motor-active cells are initialized to `True`. The motor tasks also contain standalone-test behavior. Verify startup behavior with the wheels clear of the ground before placing the robot on the course.

## Program structure

`Mastermind` sequences the mission and calculates left and right wheel-speed setpoints from line-sensor and IMU feedback. The two motor tasks use PI control with observer-estimated wheel velocity as feedback. Each motor task publishes its velocity estimate for use in mission calculations. The bump-switch callback places events in a shared queue, and the user-button task controls the mission-active flag.

The following periods and priorities are configured in the supplied `main.py`:

| Task | Period | Priority |
| --- | ---: | ---: |
| `R_Motor` | 20 ms | 1 |
| `L_Motor` | 20 ms | 1 |
| `Mastermind` | 40 ms | 2 |
| `Switches` | 30 ms | 3 |
| `BlueBtn` | 25 ms | 2 |

These are configured scheduler periods, not measured execution times. Use the scheduler's profiling output and target-hardware tests to evaluate actual timing.

## Calibration and adaptation

- `line_calibration.json` stores the recorded black and white line-sensor values; `BNO_calibration.json` stores the IMU calibration profile. Recalibrate when appropriate for the hardware or operating conditions.
- The mission states, distances, steering parameters, and turn commands are course-specific. Review `task_mastermind.py` before attempting a different layout.
- Motor gains and other shared defaults are configured in `main.py`. Validate changes on the robot and keep the wheels clear of obstructions during initial tests.

See the [project portfolio](https://lkasper04.github.io/ME-4305-Term-Project/) for the control architecture, task and state diagrams, course strategy, and video demonstrations.
