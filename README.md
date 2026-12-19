# Romi Autonomous Navigation | ME 4305

MicroPython firmware for a differential-drive Romi robot. The system uses a 13-channel line sensor, wheel encoders, a BNO055 IMU, bump switches, and cooperative tasks for mission sequencing and motor control.

**Team:** Lucas Kasper and Noah Malak  
**Project portfolio:** [View the project site](https://lkasper04.github.io/ME-4305-Term-Project/)

## Requirements

- STM32 board with compatible MicroPython firmware, including `pyb` and `ulab`.
- Differential-drive Romi platform with two motors and encoders, a 13-channel line sensor, BNO055 IMU, bump switches, and a user button.
- The `cotask.py` cooperative scheduler from the ME 4305 course library and must be available on the board.
- A serial console such as PuTTY for calibration prompts and runtime output.

The code also imports standard or firmware-provided modules including `math`, `time`, `json`, `array`, `struct`, `gc`, `machine`, and `micropython`. The selected MicroPython build must provide the required APIs.

## Program files

| File | Purpose |
| --- | --- |
| `boot.py` | Initializes motor-driver sleep and PWM pins to low at boot |
| `main.py` | Configures hardware, calibration, shared objects, and scheduled tasks |
| `task_mastermind.py` | Mission state machine, steering, lane changes, turns, and distance moves |
| `taskmotor.py` | Independent motor control tasks and observer integration |
| `closedloop.py` | Discrete PI controller and conditional anti-windup |
| `motorobserver.py` | Motor state observer using MATLAB-exported matrices |
| `motordriver.py`, `encoder.py` | Motor-driver and quadrature-encoder interfaces |
| `linesensor.py`, `line_calibration.py` | Line-sensor readings, normalization, and calibration helpers |
| `BNO055.py` | IMU communication and calibration |
| `taskswitch.py`, `task_button.py` | Bump-switch event handling and debounced mission-start button |
| `task_share.py` | Shared data and queue support; the bump queue uses this module |
| `cotask.py` | Course-provided ME 4305 cooperative scheduler; not included in this package |

The uploaded copies were renamed to the module names above for this package. The supplied project modules are included; the course-provided `cotask.py` scheduler is not included in this package.

## Setup and operation

1. Copy the program files to the MicroPython board, preserving their filenames. Add the ME 4305 library’s `cotask.py` to the board and confirm the pin assignments in `main.py` and `boot.py` match the hardware.
2. Connect to the serial console. Run `main.py` or use the board's normal startup behavior. `boot.py` sets the motor sleep and PWM pins low during boot.
3. If `line_calibration.json` is absent or invalid, the program prompts for black and white line-sensor readings and saves calibration data. If a valid `BNO_calibration.json` profile is unavailable, the program starts IMU calibration and saves a profile. Existing valid calibration files may be copied to the board; they were not included in this package.
4. Position the robot at the course starting point and press the blue user button to start the mission.
5. Interrupting the scheduler with `KeyboardInterrupt` disables the motor drivers and prints the task profile. Measure task timing on the target hardware before making timing claims.

**Startup behavior:** `main.py` initializes both motor-active cells to `True`. Consequently, the motor tasks can enter their standalone-test logic before the mission button is pressed; with empty `setpoint` and `duration` lists, their code defaults to a zero setpoint and a 1,000 ms test duration. Verify this behavior on the target hardware when preparing a run.

## Control and task structure

Mastermind uses line-sensor and IMU measurements with estimated wheel velocities to produce left and right speed setpoints. Each motor task uses its own observer estimate for PI velocity feedback and publishes that estimate to Mastermind for distance estimation. A switch interrupt callback adds bump events to `bump_queue`; Mastermind consumes them. The blue-button task sets the shared mission flag.

| Task | Period | Priority |
| --- | ---: | ---: |
| `R_Motor` | 20 ms | 1 |
| `L_Motor` | 20 ms | 1 |
| `Mastermind` | 40 ms | 2 |
| `Switches` | 30 ms | 3 |
| `BlueBtn` | 25 ms | 2 |

Periods are configured values; actual scheduling performance requires profiling on the hardware.

## Project site files

- `index.md` contains the portfolio page.
- `assets/` contains the photographs, task and state diagrams, controller diagrams, and observer-response plot.
- `_config.yml` provides the Jekyll theme configuration.
