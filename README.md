# Stewart Platform

A 6-DOF Stewart platform that balances a ball on a resistive touch panel, built
around an STM32G0B1RET6. The platform runs closed-loop ball-balancing (PID) using
touch-panel feedback, or accepts manual tilt commands from a desktop application.
An onboard MPU6050 reports the actual platform orientation for monitoring.

## Features

- **Inverse kinematics** for a 6-servo rotary Stewart platform, solved on-device.
- **Ball-balancing mode** — PID control driving the ball to the panel centre.
- **Manual mode** — direct roll/pitch tilt commands over UART.
- **Real-time desktop monitor** (Python/Tkinter) for live plotting and control.
- **Onboard IMU** (MPU6050, Kalman-filtered angles) for orientation telemetry.

## Hardware

| Component      | Detail                                            |
|----------------|---------------------------------------------------|
| MCU            | STM32G0B1RET6 (Cortex-M0+, 64 MHz, no FPU)        |
| Actuators      | 6 × servo motors (one timer channel each)         |
| Position sense | 5-wire resistive touch panel (single ADC channel) |
| Orientation    | MPU6050 IMU over I²C                               |
| Host link      | USB–serial adapter, 115200 baud                   |

### Pin assignments

| Function                     | Pin            |
|------------------------------|----------------|
| Servo PWM ×6                 | TIM1/2/3/4/14/15 — channel 1 |
| Touch panel — Upper-Left     | PB1            |
| Touch panel — Upper-Right    | PA9            |
| Touch panel — Lower-Left     | PA1            |
| Touch panel — Lower-Right    | PA4            |
| Touch panel — ADC sense      | ADC1, channel 7 |
| Status/mode LED              | PA5            |
| MPU6050                      | I²C1           |
| Host UART                    | USART2 (115200) |

## How it works

A TIM16 interrupt at **200 Hz** reads the touch panel in two alternating phases
(the X and Y axes share one ADC channel, so each axis is driven a full period
ahead to let the resistive divider settle). A complete X/Y pair is produced every
two periods, giving a **100 Hz control loop**.

The interrupt only samples and filters; the main loop does the heavy work when a
new sample pair is ready:

1. Compute the target tilt — from the PID controller (balance mode) or the manual
   setpoint.
2. Solve inverse kinematics for the commanded tilt and platform height.
3. Convert IK horn angles to servo commands and update the PWM outputs.
4. Read the IMU and transmit a telemetry frame to the host.

The platform operates in one of three modes, selected over UART:

- **IDLE** — awaiting mode selection (no servo motion).
- **MANUAL** — applies roll/pitch tilt commands from the host.
- **PID** — balances the ball toward the panel centre.

The onboard LED is **on** in manual mode and **off** in balance mode.

## Communication protocol

Binary, 115200 baud, over USART2.

**Host → MCU (4-byte command frames):**

| Command | Bytes                                  | Meaning                |
|---------|----------------------------------------|------------------------|
| Manual  | `'M'` + roll(int8) + pitch(int8) + `0` | Manual tilt, degrees   |
| Balance | `'B'` + `0` + `0` + `0`                | Enter ball-balance mode |

**MCU → Host (17-byte telemetry frame, little-endian):**

```
0xAB  sensor_x(f32)  ik_x(f32)  sensor_y(f32)  ik_y(f32)
```

`sensor_*` are the IMU's Kalman-filtered angles; `ik_*` are the commanded tilt
angles. All values are in degrees. The firmware self-resynchronizes if the byte
window is shifted (e.g. a stray byte during USB enumeration on cold boot).

## Repository layout

```
Core/
  Inc/
    platform_config.h    Geometry, servo, PID, and protocol constants (tune here)
    stewart_kinematics.h IK API
    pid.h  servo.h  ...
  Src/
    main.c               Init, control loop, TIM16 + UART interrupt handlers
    stewart_kinematics.c Inverse kinematics
    pid.c                PID controller
    servo.c              Angle → PWM driver
    mpu6050.c            IMU driver
monitor.py               Desktop monitor / control application
CMakeLists.txt           Build configuration
```

Most physical parameters — leg geometry, servo calibration (neutral, invert,
per-servo offsets), PID gains, and the tilt limit — live in
[`platform_config.h`](Core/Inc/platform_config.h) and can be adjusted without
touching the rest of the code.

## Building and flashing

The firmware uses the STM32Cube CMake toolchain (Ninja + arm-none-eabi-gcc).

```sh
cmake --preset Debug      # or Release
cmake --build --preset Debug
```

Flash the resulting ELF/HEX from `build/Debug/` with your preferred tool
(STM32CubeProgrammer, OpenOCD, or the STM32 VS Code extension).

> The project is generated from `StewartPlatform.ioc`. Regenerating with
> STM32CubeMX will overwrite the CubeMX-managed init code in `main.c` and the
> peripheral headers; the application modules under `Core/` are hand-maintained.

## Desktop monitor

`monitor.py` provides live plots of the measured vs. commanded angle per axis,
plus mode selection and manual control.

```sh
pip install pyserial matplotlib
python monitor.py [PORT]     # default: /dev/ttyACM0
```

- **Manual** — enter X/Y tilt angles (±13°) and send them to the platform.
- **Referans Takibi** — start ball-balancing mode.

## Tuning

PID gains, the proportional scaling, and the integral/output limits are defined
in [`platform_config.h`](Core/Inc/platform_config.h). The ball-on-plate plant is
a double integrator, so derivative action is needed for damping; the shipped
gains are a starting point for bench tuning. The desktop monitor's measured-vs-
commanded plot is the intended tuning instrument.

## MPU6050
The MPU6050 driver is developed by [`Bulanov Konstantin`](https://github.com/leech001/MPU6050)