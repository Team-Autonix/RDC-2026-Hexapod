<div align="center">

# Hexapod Autonomous Platform — Team Autonix

[![Hardware Status](https://img.shields.io/badge/Hardware-Hexapod%20v1.0-blue?style=for-the-badge&logo=altiumdesigner)](#hardware-specification)
[![Firmware](https://img.shields.io/badge/MCU-STM32F411%20(ARM%20Cortex--M4)-00599C?style=for-the-badge&logo=stmicroelectronics)](#firmware-architecture)
[![Actuation](https://img.shields.io/badge/Actuation-18%C3%97%20Servos%20%2B%20PCA9685-FF6F00?style=for-the-badge)](#hardware-specification)
[![License](https://img.shields.io/badge/License-MIT-green.svg?style=for-the-badge)](LICENSE)

*An autonomous 6-legged (hexapod) robotic platform designed for complex terrain navigation, multi-sensor feedback, and object manipulation in the Robotic Design Competition.*

[Mission Objectives](#mission-tasks--competition-objectives) • [Hardware Specification](#hardware-specification) • [Repository Structure](#repository-structure) • [Firmware Architecture](#firmware-architecture) • [Getting Started](#getting-started)

</div>

---

## Mission Tasks & Competition Objectives

The robot is engineered to autonomously execute multi-stage competition challenges using state-machine-driven task management:

* **Hexapod Gait Kinematics**: Dynamic 6-legged tripod and wave gaits for stable omnidirectional locomotion across obstacles.
* **Line Following**: IR reflectance array feedback for precise path and track alignment.
* **Wall Following**: High-speed distance sensor array integration for continuous wall-distance regulation and corner navigation.
* **Color Detection**: Real-time optical color sensing to categorize targets and match mission payload requirements.
* **Ball Grabbing & Placement**: Custom multi-axis end-effector and gripper mechanism for target acquisition, pick-and-place operations, and accurate target zone deposition.

---

## Hardware Specification

| Subsystem | Components & Implementation |
| :--- | :--- |
| **Main Processing Unit** | STM32F411 (ARM Cortex-M4 @ 100 MHz, FPU, 512KB Flash) |
| **Actuation & Leg Kinematics** | 6 Legs (3 DOF per leg = 18 Servos) + Gripper/Manipulator Servos |
| **Servo Control Drivers** | Multi-channel I2C PWM Servo Drivers (PCA9685) with dedicated power bus |
| **Line & Wall Sensing** | Multi-channel analog/digital IR reflectance array + Time-of-Flight / Ultrasonic distance sensors |
| **Color Sensing** | Optical RGB Color Sensor module (I2C/Frequency output) |
| **Manipulator Mechanism** | Custom 3D-printed articulated ball gripper with end-effector force feedback |
| **Power Distribution** | Dual-rail high-current PCB layout separating high-noise servo power planes from sensitive MCU logic |

---

## Repository Structure

```text
.
├── docs/                   # System block diagrams, pinout schedules, and competition rules
│   └── assets/             # CAD renders, kinematic diagrams, and task flowcharts
├── hardware/
│   ├── mechanical/         # SOLIDWORKS models for 6-legged chassis, leg joints, and gripper assembly
│   └── electronics/        # Altium PCB projects, schematic PDFs, and Gerber manufacturing files
├── firmware/               # STM32F411 C/C++ source code
│   ├── Core/               # Main FSM loop, leg kinematics, gait generators, and task routines
│   └── Drivers/            # Hardware drivers for PCA9685, I2C/SPI sensors, ADC sampling, and timers
├── software/               # Telemetry logging and leg calibration scripts
├── .gitignore              # Configured for STM32CubeIDE, SOLIDWORKS, and Altium outputs
├── LICENSE                 # Repository license
└── README.md               # Main documentation
