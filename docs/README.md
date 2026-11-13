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

- **Official Competition Task Sheet** — Complete problem statement, arena layout, rules, and evaluation criteria.  
  [![Task Sheet](https://img.shields.io/badge/Open_PDF-task__sheet.pdf-D32F2F?style=flat-square&logo=adobeacrobatreader&logoColor=white)](./assets/task_sheet.pdf)

---

## Hardware Datasheets

Click any badge below to open the corresponding local datasheet:

- **STM32F411CE (Black Pill)** — Main ARM Cortex-M4F Microcontroller  
  [![Datasheet](https://img.shields.io/badge/Open_PDF-stm32f411ce.pdf-00599C?style=flat-square&logo=adobeacrobatreader&logoColor=white)](./assets/datasheets/stm32f411ce.pdf)

- **PCA9685** — 16-Channel 12-Bit I2C PWM Servo Driver  
  [![Datasheet](https://img.shields.io/badge/Open_PDF-PCA--9685.pdf-FF6F00?style=flat-square&logo=adobeacrobatreader&logoColor=white)](./assets/datasheets/PCA-9685.pdf)

- **PCF8575** — 16-Bit I2C I/O Port Expander  
  [![Datasheet](https://img.shields.io/badge/Open_PDF-pcf8575.pdf-6A1B9A?style=flat-square&logo=adobeacrobatreader&logoColor=white)](./assets/datasheets/pcf8575.pdf)

- **VL53L0X** — Time-of-Flight (ToF) Laser Distance Sensor (`I2C`)  
  [![Datasheet](https://img.shields.io/badge/Open_PDF-vl53l0x.pdf-2E7D32?style=flat-square&logo=adobeacrobatreader&logoColor=white)](./assets/datasheets/vl53l0x.pdf)

- **HC-05** — Bluetooth Serial Transceiver Module (`UART`)  
  [![Datasheet](https://img.shields.io/badge/Open_PDF-HC05.pdf-1565C0?style=flat-square&logo=adobeacrobatreader&logoColor=white)](./assets/datasheets/HC05.pdf)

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
