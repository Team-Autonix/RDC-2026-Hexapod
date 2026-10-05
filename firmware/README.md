# Hexapod Firmware Guidelines & Peripheral Driver Reference

Welcome to the **Team Autonix Hexapod Firmware Module**. This directory contains the main embedded C codebase, custom component drivers, and hardware abstraction layer (HAL) setups for the **STM32F411** microcontroller.

---

## Developer Onboarding & Tutorials

If you are new to STM32 development, HAL configurations, or STM32CubeIDE setup, please review the tutorial playlist below before contributing code:

* **Recommended Course**: [STM32CubeIDE Tutorial Playlist (YouTube)](https://www.youtube.com/watch?v=zCfj357c9LI&list=PLnMKNibPkDnFlFe2NTzTLsh4Acoh-cvYR)

---

## Component Driver Libraries Overview

The custom peripheral driver modules are integrated directly into `Core/Inc/` and `Core/Src/`. Below is a breakdown of the specific component drivers available for implementation:

### 1. PCA9685 — 16-Channel 12-Bit PWM Servo Driver
* **Files**: `pca9685.h` / `pca9685.c`
* **Bus Interface**: I2C
* **Purpose**: Generates high-resolution PWM signals at 50Hz–330Hz for the hexapod leg servos, relieving the STM32 MCU timer peripherals from driving multiple individual servo channels.

### 2. PCF8575 — 16-Bit I2C I/O Port Expander
* **Files**: `pcf8575.h` / `pcf8575.c`
* **Bus Interface**: I2C
* **Purpose**: Expands general-purpose digital input/output (GPIO) lines over two I2C wires. Used for reading digital IR reflectance sensors, reading pushbuttons, or driving indicator LEDs.

### 3. VL53L0X — Time-of-Flight (ToF) Distance Sensor
* **Files**: `VL53L0X.h` / `VL53L0X.c`
* **Bus Interface**: I2C
* **Purpose**: Provides millimeter-accurate laser distance measurement for wall-following routines, obstacle avoidance, and target alignment prior to grabbing objects.

### 4. UART Transmit Module — Debug Logging & Telemetry
* **Files**: `uart_transmit.h` / `uart_transmit.c`
* **Bus Interface**: USART / UART
* **Purpose**: Provides non-blocking and formatted serial string transmission functions over UART for live telemetry logging and real-time debugging via a USB-to-UART adapter or wireless module.

---

## Folder Architecture (`Core/`)

```text
firmware/
├── Core/
│   ├── Inc/                       # Header Files
│   │   ├── main.h                 # Global system definitions & pin aliases
│   │   ├── pca9685.h              # PCA9685 Servo Driver header
│   │   ├── pcf8575.h              # PCF8575 I/O Expander header
│   │   ├── stm32f4xx_hal_conf.h   # STM32 HAL library enablement configuration
│   │   ├── stm32f4xx_it.h         # Interrupt handler declarations
│   │   ├── uart_transmit.h        # UART serial debugging header
│   │   └── VL53L0X.h              # VL53L0X ToF sensor driver header
│   │
│   └── Src/                       # Source Files
│       ├── main.c                 # Primary initialization, FSM state machine, & main loop
│       ├── pca9685.c              # PCA9685 driver implementations
│       ├── pcf8575.c              # PCF8575 driver implementations
│       ├── stm32f4xx_hal_msp.c    # MCU specific hardware initialization (Clocks, GPIO, DMA)
│       ├── stm32f4xx_it.c         # Interrupt service routines (ISRs)
│       ├── syscalls.c             # Low-level system calls
│       ├── sysmem.c               # Memory allocation routines
│       ├── system_stm32f4xx.c     # System clock configuration
│       ├── uart_transmit.c        # UART driver implementation
│       └── VL53L0X.c              # VL53L0X ToF driver implementations
