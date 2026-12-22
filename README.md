# Obstacle Avoidance Robot (Tiva C, FreeRTOS)

Firmware for a two-wheel robot on the TM4C123GH6PM (ARM Cortex-M4F). It measures distance with HC-SR04 ultrasonic sensing, decides whether to drive or turn, and controls the motors through an L298N driver.

## How it works

Three FreeRTOS tasks run in sequence using direct-to-task notifications:

| Task | Priority | Role |
|---|---|---|
| `vReadTask` | 3 | Reads the ultrasonic distance |
| `vPredictTask` | 2 | Chooses forward or turn |
| `vDriveTask` | 1 | Drives the wheels and logs over UART (9600 baud) |

In this version the decision in `main.c` compares the distance with a 20 cm threshold. `ann.h` holds a small three-input perceptron for the same decision, available as an alternative.

## Files

- `main.c`: drivers, tasks and startup
- `MotorControl.c/.h`: wheel direction control
- `ann.h`: perceptron decision function
- `driverlib/`, `inc/`: TI TivaWare library (Texas Instruments, under its own licence terms)
- `RTE/`: Keil device files and FreeRTOS configuration

## Build

Open `test.uvprojx` in Keil uVision with the TM4C device pack and the ARM CMSIS-FreeRTOS pack installed, then build and flash.

University embedded systems course project, Spring 2025.
