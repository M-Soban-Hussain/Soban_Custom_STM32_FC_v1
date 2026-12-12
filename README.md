# Soban Custom STM32 Flight Controller v1

A hand-built quadcopter flight controller for the STM32F401CCU6: tiny Cortex-M4, four ESC signals, and a rather serious responsibility to keep the propellers pointed the right way.

This is the CubeIDE firmware project, not a ready-to-fly product. It was created as an experimental custom flight controller; hardware, wiring, tuning, and failsafe behavior need careful validation before any propellers go near it.

## What it does

The firmware configures the STM32F401CCU6 at 84 MHz and runs a nominal 100 Hz control loop. Its current implementation:

- Reads acceleration and angular rate from an MPU6050 over I2C1 and applies per-axis calibration constants.
- Estimates roll and pitch with a complementary filter.
- Captures four PWM receiver channels with TIM3 input capture (roll, pitch, throttle, yaw).
- Filters the receiver inputs, applies a stick deadband, and maps roll and pitch to ±30° targets.
- Runs roll and pitch PID calculations and mixes their outputs into four motor commands for an X quad.
- Assigns 1,000–2,000 compare counts to four TIM2 ESC outputs; see the timing note below.
- Disarms below the configured throttle cutoff and disarms if estimated roll or pitch exceeds 60°.
- Includes USB CDC debug and Phyphox-style six-value sensor telemetry helper functions.

A few details matter when interpreting that list: the QMC5883L magnetometer initialization call is commented out, although its read function is still called during attitude calculation; yaw PID is calculated nowhere in the active flight-control path (the mixer sets yaw correction to zero); and telemetry sending/debug printing are commented out in the main loop. The BMP180 and VL53L0X drivers are bundled but are not used by the active flight loop.

## Target and pin map

| Function | MCU pins / peripheral |
| --- | --- |
| ESC outputs 1–4 | PA0–PA3, TIM2 CH1–CH4 |
| PWM receiver inputs 1–4 | PA6, PA7, PB0, PB1, TIM3 CH1–CH4 |
| I2C sensor bus | PB6 SCL, PB7 SDA, I2C1 |
| USB Full-Speed device | PA11 DM, PA12 DP, USB CDC |

The project targets the STM32F401CCU6 in UFQFPN48 package, uses an external 25 MHz HSE, and was generated/configured with STM32CubeIDE and STM32Cube firmware package STM32Cube FW_F4 V1.28.3. Check the .ioc file before changing clocks, pins, or peripheral setup. Confirm your board's oscillator and wiring match the configuration.

**TIM2 timing note:** The source names motor values in microseconds, but the configured TIM2 prescaler is 71. With the 84 MHz APB1 timer clock, its counter runs at about 1.167 MHz, so compare values 1,000–2,000 correspond to about 857–1,714 µs, and ARR 19,999 gives about a 17.14 ms period (58.3 Hz). Treat these as current timer counts, not verified ESC microseconds; verify the signal on your board and set timer timing for your ESCs before connecting motors.

## Hardware you need

- STM32F401CCU6 board (often sold as a “Black Pill”; verify the exact board revision and oscillator).
- MPU6050 IMU connected to I2C1.
- A PWM receiver compatible with the four expected channels; the source comments identify a FlySky iA6B.
- Four ESCs and motors, with signal grounds and power wiring appropriate for your hardware.
- USB connection for device power/programming and optional CDC interface.

This repository does not include a wiring diagram, board-specific bootloader instructions, or calibration procedure. Verify voltage levels, pin mapping, common ground, ESC protocol/pulse expectations, receiver channel order/range, and sensor orientation against your actual hardware. Do not assume pin names or connector order on a breakout board match the MCU pin map.

## Clone and open the project

Install **STM32CubeIDE** (including its bundled GNU Arm toolchain and ST-LINK tools) and make sure the STM32Cube **F4** firmware package version 1.28.3 is available in the IDE.

~~~bash
git clone https://github.com/M-Soban-Hussain/Soban_Custom_STM32_FC_v1.git
cd Soban_Custom_STM32_FC_v1
~~~

In STM32CubeIDE:

1. Choose **File → Import → General → Existing Projects into Workspace**.
2. Select the cloned Soban_Custom_STM32_FC_v1 directory and finish the import.
3. If CubeIDE asks to resolve a missing STM32CubeF4 package, install/select version 1.28.3 through the IDE's firmware-package manager.
4. Review the selected build configuration, then choose **Project → Build Project** (or click the build icon).
5. Connect a compatible ST-LINK/debug probe, select the correct target and programming/debug configuration, and use **Run → Debug** or **Run → Run** to flash it.

The checked-in Debug/ directory is the build output included with the original project. It may be stale or machine/toolchain-specific; use CubeIDE to clean and rebuild for your setup. The .ioc, .project, .cproject, linker script, source, HAL/CMSIS files, USB middleware, and IDE launch configuration are included.

## Before powering motors

**Remove all propellers** while building, flashing, calibrating, and testing. First verify the firmware builds, the IMU axes respond as expected, receiver channels and failsafe behavior are understood, and each ESC output maps to the intended motor. Use a restrained test setup and increase testing gradually.

The current source should be treated as experimental. In particular, its arming logic arms when raw throttle exceeds 1,100 µs and disarms below 1,050 µs; the code does not implement a receiver-signal-loss timeout. The 60° tilt cutoff is not a substitute for a complete failsafe. Validate or redesign these behaviors, sensor initialization, PID gains, motor directions/mixer, and emergency stop before flight. Never rely on this README as a safety review.

## Project layout

- Core/Src/main.c — sensor access, attitude estimate, receiver capture, PID, motor mixer, and main loop.
- Core/Inc/ — application and HAL configuration headers.
- Drivers/ — STM32F4 HAL and CMSIS device/core files.
- USB_DEVICE/, Middlewares/ — USB CDC device interface and ST USB middleware.
- Soban_Custom_STM32_FC_v1.ioc — CubeMX/CubeIDE peripheral and pin configuration.
- STM32F401CCUX_FLASH.ld — flash linker script.
- Debug/ — generated build artifacts as present in the original project.
- STM32_GY86_I2C_HAL-main.zip — bundled sensor-driver archive.

The project also contains BMP180 and VL53L0X driver source. Their presence alone does not mean those sensors are initialized or used by this flight-controller loop.

