# Mechatronics: Autonomous Romi Robot

**ME 4305 – Mechatronics | Cal Poly San Luis Obispo**

### 👉 [Project page: full write-up, diagrams, and demonstration video](https://jonsiegel.github.io/Mechatronics-Autonomous-Romi-Robot/me4305.html)

<p align="center"><img src="docs/assets/figures/romi_assembled.png" alt="Romi robot on the line-following track" width="360"><br><em>Romi before the bump switches were added for the term project.</em></p>

## What this is

MicroPython firmware for a Pololu Romi robot on an STM32 NUCLEO-L476RG. From a single press of the Nucleo's blue button, Romi runs the ME 4305 term-project course fully autonomously: it follows lines, switches lines, navigates by encoder distance and IMU heading, finds a wall with its bump switches, and follows a circle. The code is organized in layers: hardware drivers, a PI wheel-speed controller with a velocity observer, and finite-state-machine tasks run by a cooperative scheduler.

The [project page](https://jonsiegel.github.io/Mechatronics-Autonomous-Romi-Robot/me4305.html) explains how it all works. This README covers where the files are and how to set up and run the firmware.

## Where the files are

```
├── README.md
├── src/                       # Firmware: copy everything here to the board's flash
│   ├── main.py                # Entry point: loads calibrations, builds objects, runs the scheduler
│   ├── TaskLBJ.py             # Line task: runs the course (11 states)
│   ├── TaskMotor_Audit.py     # Motor task, one per wheel: 10 ms PI speed loop with observer feedback
│   ├── taskuser_lab5.py       # User task: blue-button start, plus the serial tuning menu from the labs
│   ├── ClosedLoop.py          # PI controller with anti-windup, and the 3-state velocity observer
│   ├── MotorDriver.py         # Motor PWM / direction / enable
│   ├── Encoder.py             # Quadrature encoder with timer-overflow correction
│   ├── IMUDriver.py           # BNO055 IMU over I²C
│   ├── sensorDriver.py        # 13-channel line sensor: normalization and centroid
│   ├── BumpDriver.py          # Left/right bump switches
│   ├── dataclass.py           # Container for logged test data (used by the serial menu)
│   ├── boot.py                # Default boot configuration (no changes)
│   ├── line_calibration.json  # This robot's white/black line-sensor readings
│   ├── imu_calibration.json   # This robot's saved 22-byte BNO055 calibration profile
│   ├── line_calibration.py    # Course-provided: line-sensor calibration storage
│   ├── imu_calibrate.py       # Course-provided: IMU calibration storage
│   └── sensor_bar_graph.py    # Course-provided: live line-sensor bar graph for testing
└── docs/                      # Source for the GitHub Pages project page
```

**Not included:** `cotask.py`, the course-provided cooperative scheduler. `main.py` imports it, so it must be on the board.

## What you need

**Hardware**
- Pololu Romi Chassis Kit (item #3506): base plate, wheels, ball caster, and battery contacts, running on 6 AA batteries
- Two Pololu 120:1 Mini Plastic Gearmotors HP with extended motor shaft (item #1520)
- Pololu Romi Encoder Pair Kit, 12 CPR (item #3542)
- Pololu Motor Driver and Power Distribution Board for Romi Chassis (item #3543), which has two DRV8838 motor drivers
- Pololu QTR-HD-13A Reflectance Sensor Array: 13 channels, 4 mm pitch, analog output (item #4213)
- Adafruit BNO055 9-DOF Absolute Orientation IMU Fusion Breakout (product #2472)
- Pololu bumper switch assemblies for Romi, one left and one right
- STM32 NUCLEO-L476RG microcontroller board, mounted on a Shoe of Brian adapter board (the course's USB adapter for the Nucleo)
- A USB cable

**Software**
- A MicroPython build for the Nucleo that includes `pyb` and `ulab`
- `cotask.py` from the course
- A serial terminal such as PuTTY, for startup messages and the tuning menu

### Pin assignments (from `main.py`)

| Hardware | Pins / peripherals |
|---|---|
| Left motor | PWM **PB9** (TIM4 CH4), direction **PB3**, enable **PB6** |
| Right motor | PWM **PB8** (TIM4 CH3), direction **PB5**, enable **PB4** |
| Motor PWM timer | TIM4 at 5 kHz |
| Left encoder | TIM1, **PA8** / **PA9** |
| Right encoder | TIM3, **PC6** / **PC7** |
| Line sensor (channels 1–13) | **PA0, PA1, PC1, PA4, PC5, PB0, PA6, PC3, PA7, PC2, PB1, PC0, PC4** |
| Line sensor emitters | **PC12** (even), **PC10** (odd); ADC sampling on TIM8 at 5 kHz |
| BNO055 IMU | I²C bus 2 at 100 kHz, address 0x28 |
| Bump switches | Left **PB15**, right **PC11** (internal pull-ups) |
| Start button | Nucleo blue user button |

## Setup and running

1. Flash the Nucleo with MicroPython (with `pyb` and `ulab`).
2. Copy everything in `src/`, plus `cotask.py`, to the board's flash.
3. **Check the calibration.** Both `.json` files are specific to this robot and track. On a different robot or surface, recalibrate first:
   - **Line sensor:** measure the averaged readings of all 13 channels over white and then black, and save them with `line_calibration.py`. `main.py` refuses to start if the file is missing or has too little contrast between white and black.
   - **IMU:** run the recalibration routine in the comment block in `main.py` (also in `IMUDriver.py`), move the robot until the gyro and accelerometer report fully calibrated, and it saves a new `imu_calibration.json`.
4. **Check the battery voltage.** The motor task converts controller voltage to PWM duty using `motor_supply_voltage = 8.80` in `TaskMotor_Audit.py`. Update it if your batteries measure differently.
5. **Test with the wheels off the ground first.** Then reset the board with Romi at the start of the course. A serial terminal should show the calibration messages.
6. **Press the blue button to start the run.** Press it again to stop.
7. To stop the program, press Ctrl-C in the serial terminal. This disables both motors and prints each task's timing profile.

The serial tuning menu from the labs still works: press `h` in the terminal to print it. It can set wheel-speed setpoints and PI gains, and start line following from the keyboard.

## Settings tuned for this course

The course-specific moves are lists at the top of `TaskLBJ.run()`: the pivot angles (degrees, measured by the IMU) and the forward and backward distances (encoder counts). Nominal speed, line-following gain, and yaw-rate gain are set where `main.py` creates the line task. On a different course layout, these need to be measured and tuned again.

**Encoder conversion note:** the motor task converts encoder counts to radians with 720 counts/rev, while the line task's dead reckoning and pivot settling check use 1440 counts/rev. Each part was tuned with its own conversion, so keep them as they are unless you retune both.

