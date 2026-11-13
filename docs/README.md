<div align="center">

# Project Documentation & Hardware Datasheets

[![Competition](https://img.shields.io/badge/Task-Competition%20Guidelines-D32F2F?style=for-the-badge)](./assets/task_sheet.pdf)
[![MCU](https://img.shields.io/badge/MCU-STM32F411CE-00599C?style=for-the-badge&logo=stmicroelectronics)](./assets/datasheets/stm32f411ce.pdf)
[![Hardware](https://img.shields.io/badge/Docs-Component%20Datasheets-2E7D32?style=for-the-badge)](#hardware-datasheets)

*Centralized reference hub for Team Autonix's competition task specifications and hardware module documentation.*

</div>

---

## Competition Task Description

> [!IMPORTANT]
> Review all arena dimensions, mission objectives, and scoring rules before modifying firmware parameters or mechanical limits.

- **[Official Task Sheet (`task_sheet.pdf`)](./assets/task_sheet.pdf)** — Complete competition problem statement, rules, and evaluation criteria.

---

## Hardware Datasheets

Direct links to the local PDF datasheets for all onboard controllers, drivers, and sensors:

| Component | Role / Interface | Local Datasheet |
| :--- | :--- | :---: |
| **STM32F411CE** (Black Pill) | Main ARM Cortex-M4 Microcontroller | [stm32f411ce.pdf](./assets/datasheets/stm32f411ce.pdf) |
| **PCA9685** | 16-Channel 12-Bit I2C PWM Servo Driver | [PCA-9685.pdf](./assets/datasheets/PCA-9685.pdf) |
| **PCF8575** | 16-Bit I2C I/O Port Expander | [pcf8575.pdf](./assets/datasheets/pcf8575.pdf) |
| **VL53L0X** | Time-of-Flight (ToF) Laser Distance Sensor (I2C) | [vl53l0x.pdf](./assets/datasheets/vl53l0x.pdf) |
| **HC-05** | Bluetooth Serial Transceiver Module (UART) | [HC05.pdf](./assets/datasheets/HC05.pdf) |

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
