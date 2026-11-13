<div align="center">

# Project Documentation & Hardware Datasheets

*Centralized reference hub for Team Autonix's competition task specifications and hardware module documentation.*

[Task Description](#competition-task-description) • [Hardware Datasheets](#hardware-datasheets) • [Directory Structure](#directory-structure)

</div>

---

## Competition Task Description

> [!IMPORTANT]
> Review all arena dimensions, mission objectives, and scoring rules before modifying firmware parameters or mechanical limits.

- **Official Competition Task Sheet:** [task_sheet.pdf](./assets/task_sheet.pdf) — Complete problem statement, arena layout, rules, and evaluation criteria.

---

## Hardware Datasheets

- **STM32F411CE (Black Pill)** — Main ARM Cortex-M4F Microcontroller  
  Datasheet: [stm32f411ce.pdf](./assets/datasheets/stm32f411ce.pdf)

- **PCA9685** — 16-Channel 12-Bit I2C PWM Servo Driver  
  Datasheet: [PCA-9685.pdf](./assets/datasheets/PCA-9685.pdf)

- **PCF8575** — 16-Bit I2C I/O Port Expander  
  Datasheet: [pcf8575.pdf](./assets/datasheets/pcf8575.pdf)

- **VL53L0X** — Time-of-Flight (ToF) Laser Distance Sensor (`I2C`)  
  Datasheet: [vl53l0x.pdf](./assets/datasheets/vl53l0x.pdf)

- **HC-05** — Bluetooth Serial Transceiver Module (`UART`)  
  Datasheet: [HC05.pdf](./assets/datasheets/HC05.pdf)

---

## Directory Structure

```text
docs/
├── README.md
└── assets/
    ├── task_sheet.pdf
    └── datasheets/
        ├── HC05.pdf
        ├── PCA-9685.pdf
        ├── pcf8575.pdf
        ├── stm32f411ce.pdf
        └── vl53l0x.pdf
