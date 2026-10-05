<div align="center">

# STM32F411 Embedded Firmware Module

[![Target MCU](https://img.shields.io/badge/MCU-STM32F411RE%20(100MHz)-00599C?style=for-the-badge&logo=stmicroelectronics)](#hardware--mcu-configuration)
[![Toolchain](https://img.shields.io/badge/Toolchain-STM32CubeIDE%20%2F%20HAL-2196F3?style=for-the-badge)](#developer-onboarding--learning-resources)
[![Actuation](https://img.shields.io/badge/I2C--PWM-PCA9685%20(16--Ch)-FF6F00?style=for-the-badge)](#1-pca9685--16-channel-12-bit-pwm-servo-driver)
[![Sensing](https://img.shields.io/badge/ToF-VL53L0X-green?style=for-the-badge)](#3-vl53l0x--time-of-flight-distance-sensor)

*Real-time firmware, gait generation, and custom I2C/UART driver stack for Team Autonix's Autonomous Hexapod Robot.*

[Developer Onboarding](#developer-onboarding--learning-resources) • [Driver Architecture](#peripheral-driver-stack) • [Folder Structure](#directory-architecture) • [Contribution Rules](#developer-guidelines--best-practices)

</div>

---

## Developer Onboarding & Learning Resources

> [!NOTE]
> All new team members contributing to the firmware module must review the STM32 HAL framework, peripheral drivers, and IDE configurations prior to pushing code.

* **STM32CubeIDE Setup & Hardware Tools**: [STM32CubeIDE Complete Playlist (YouTube)](https://www.youtube.com/watch?v=zCfj357c9LI&list=PLnMKNibPkDnFlFe2NTzTLsh4Acoh-cvYR)
* **STM32 Microcontroller Programming**: [STM32 MCU Peripheral Programming Series (YouTube)](https://www.youtube.com/watch?v=WY1hQzMh6wo&list=PLnMKNibPkDnGZb0NkLeSRkTY79bvP7vzY)
* **Core Reference Manual**: STM32F411xC/E ARM Cortex-M4 Reference Manual (RM0383)
* **Primary IDE**: STM32CubeIDE v1.14.0+ / VS Code with STM32 Extension

---

## Peripheral Driver Stack

All custom drivers are integrated under `Core/Inc/` and `Core/Src/`. Drivers are designed to wrap low-level `HAL_I2C` and `HAL_UART` calls into high-level functional APIs.

### 1. PCA9685 — 16-Channel 12-Bit PWM Servo Driver
* **Header / Source**: `Core/Inc/pca9685.h` | `Core/Src/pca9685.c`
* **Bus Interface**: I2C (`I2C1` or `I2C2`)
* **Primary Function**: Offloads 18+ servo PWM signal generation from the main MCU timers. Configured for a 50Hz–330Hz refresh rate dedicated to leg kinematic actuation and gripper manipulation.

### 2. PCF8575 — 16-Bit I2C I/O Port Expander
* **Header / Source**: `Core/Inc/pcf8575.h` | `Core/Src/pcf8575.c`
* **Bus Interface**: I2C
* **Primary Function**: Expands digital GPIO lines over two I2C wires. Utilized for sampling line-following IR sensor arrays, reading state pushbuttons, and driving status LEDs.

### 3. VL53L0X — Time-of-Flight (ToF) Distance Sensor
* **Header / Source**: `Core/Inc/VL53L0X.h` | `Core/Src/VL53L0X.c`
* **Bus Interface**: I2C
* **Primary Function**: Provides laser-ranging distance measurements up to 2 meters for wall-following navigation loops, obstacle identification, and precision target alignment prior to grabbing objects.

### 4. UART Transmit Module — Telemetry & Debugging
* **Header / Source**: `Core/Inc/uart_transmit.h` | `Core/Src/uart_transmit.c`
* **Bus Interface**: USART2 / UART
* **Primary Function**: Provides non-blocking string formatting and serial transmission routines for real-time telemetry output, sensor calibration data, and state machine debugging.

---

## Directory Architecture

```text
firmware/
├── .ioc                            # STM32CubeMX graphical pinout & clock config file
├── Core/
│   ├── Inc/                        # C Header Files (.h)
│   │   ├── main.h                  # Global definitions, pin aliases & state flags
│   │   ├── pca9685.h               # PCA9685 I2C PWM driver definitions
│   │   ├── pcf8575.h               # PCF8575 I2C GPIO expander definitions
│   │   ├── stm32f4xx_hal_conf.h    # Active HAL module configuration
│   │   ├── stm32f4xx_it.h          # Hardware interrupt handler declarations
│   │   ├── uart_transmit.h         # Serial telemetry driver definitions
│   │   └── VL53L0X.h               # VL53L0X ToF laser distance sensor definitions
│   │
│   └── Src/                        # C Source Files (.c)
│       ├── main.c                  # System init, FSM state machine & main control loop
│       ├── pca9685.c               # PCA9685 registers & PWM duty cycle calculations
│       ├── pcf8575.c               # PCF8575 read/write bitmask implementations
│       ├── stm32f4xx_hal_msp.c     # Low-level MCU clock, GPIO, & DMA initialization
│       ├── stm32f4xx_it.c          # Interrupt Service Routines (ISRs)
│       ├── syscalls.c              # Minimal POSIX system calls
│       ├── sysmem.c                # Dynamic memory allocation management
│       ├── system_stm32f4xx.c      # Microcontroller system clock configuration
│       ├── uart_transmit.c         # Formatted UART serial logging routines
│       └── VL53L0X.c               # VL53L0X I2C initialization & range polling
