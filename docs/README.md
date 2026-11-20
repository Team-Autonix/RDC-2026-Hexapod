<div align="center">

# 🤖 Team Autonix — Project Documentation & Hardware Datasheets

*Centralized reference hub for competition task specifications, hardware modules, and mechatronic design assets.*

[![Project Status](https://img.shields.io/badge/Status-Active%20Development-blue?style=flat-square)](https://github.com/Team-Autonix)
[![Platform](https://img.shields.io/badge/Platform-STM32F411%20%7C%20ROS%202-orange?style=flat-square)](https://github.com/Team-Autonix)
[![License](https://img.shields.io/badge/License-MIT-green?style=flat-square)](./LICENSE)

[Competition Task](#-competition-task-description) • [Hardware Specifications](#-hardware-datasheets) • [Repository Layout](#-directory-structure)

</div>

---

## 📌 Competition Task Description

> [!IMPORTANT]
> **Pre-Flight Checklist:** Review all arena dimensions, mission objectives, and scoring rules thoroughly before modifying firmware control loops, gait parameters, or mechanical limits.

* **📄 Official Competition Task Sheet:** [`task_sheet.pdf`](./assets/task_sheet.pdf) — Complete problem statement, official arena layout, rulesets, and evaluation criteria.

---

## ⚡ Hardware Datasheets & Peripherals

Detailed technical documentation and component specifications for the electronic sub-assemblies powering **Autonix**:

| Component | Description | Protocol / Interface | Datasheet |
| :--- | :--- | :---: | :---: |
| **STM32F411CE** *(Black Pill)* | Main ARM® Cortex®-M4F 32-bit RISC MCU | Core Controller | [PDF](./assets/datasheets/stm32f411ce.pdf) |
| **PCA9685** | 16-Channel 12-Bit PWM Servo Driver | `I2C` | [PDF](./assets/datasheets/PCA-9685.pdf) |
| **PCF8575** | 16-Bit Low-Current I/O Port Expander | `I2C` | [PDF](./assets/datasheets/pcf8575.pdf) |
| **VL53L0X** | Time-of-Flight (ToF) Laser Distance Sensor | `I2C` | [PDF](./assets/datasheets/vl53l0x.pdf) |
| **HC-05** | Bluetooth Serial Transceiver Module | `UART` | [PDF](./assets/datasheets/HC05.pdf) |

---

## 🗂️ Directory Structure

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
