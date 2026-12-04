# Two-Wheeled Self-Balancing Robot

Course project for Embedded System Design (CE224.Q12), University of Information Technology (UIT), VNU-HCM. Instructor: Mr. Tran Ngoc Duc. December 2025.

A two-wheeled robot that balances itself, built on an STM32F401CCU6 (Black Pill) with FreeRTOS. An MPU6050 measures the tilt angle, and two DC motors with encoders keep the robot upright.

Full report: [Google Drive](https://drive.google.com/file/d/1FqUx3Trcz4oJ_H03-fAWJpXKTJU6ttZQ/view?usp=drive_link)

## Hardware

- STM32F401CCU6 (Black Pill, Cortex-M4, running at 84 MHz)
- MPU6050 accelerometer and gyroscope on I2C1
- TB6612FNG motor driver
- 2 x GA25-370 DC gear motors with quadrature encoders
- 3S Li-ion battery (11.1 V to 12.6 V) and an LM2596 buck converter

## How the control works

TIM2 interrupts at 1 kHz and wakes two FreeRTOS tasks with task notifications:

- `MPUTask` (highest priority, every 1 ms): reads the MPU6050, computes the tilt from the accelerometer with `atan2`, and merges it with the integrated gyro rate in a complementary filter (`alpha = 0.998`). The angle PID then sets the PWM of both motors (limited to ±100). If the robot tilts more than 45°, the motors are stopped.
- `ControlTask` (every 10th tick, 100 Hz): reads both encoders, filters the wheel speed, and runs a speed PID whose output (limited to ±5°) shifts the angle setpoint. This is the outer loop of a cascade controller.

The angle PID takes its D term from the filtered gyro rate instead of the derivative of the error, so a change of setpoint does not cause a jump in the output. The speed PID clamps its integral to ±100.

## Pins

From `2_wheel_robot.ioc`:

| Function | Pins |
|----------|------|
| MPU6050 I2C1 SCL / SDA | PB8 / PB9 |
| Motor PWM A / B (TIM1 CH1 / CH2) | PA8 / PA9 |
| Motor A direction | PB3, PB4 |
| Motor B direction | PA3, PA4 |
| Encoder 1 (TIM3 CH1 / CH2) | PA6 / PA7 |
| Encoder 2 (TIM4 CH1 / CH2) | PB6 / PB7 |
| Other GPIO outputs labelled A1, A2, B1, B2 | PB14, PB15, PB13, PB12 |
| USB (virtual COM port for debugging) | PA11 / PA12 |
| Status LED | PC13 |

## Building

1. Open the folder in STM32CubeIDE with File > Open Projects from File System.
2. Build, connect an ST-Link and flash.
3. Wire the parts as in the pin table and mount the MPU6050 flat.

## Known issues in this version

- The gyro integration uses `MPU_DT = 0.5 ms`, while `MPUTask` runs every 1 ms. The speed loop uses 5 ms for its time step while running every 10 ms.
- The gyro and accelerometer calibration (`MPU6050_Calib`) is commented out in `Robo_Init`, so the offsets start at 0.

## Team

- Nguyen Viet Thien Nhan (23521086): PID algorithm, motor driver, hardware design
- Nguyen Dinh Nhat Nguyen (23521043): MPU6050 driver, system configuration (I2C, timers), hardware assembly
