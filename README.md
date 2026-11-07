<p align="center">
  <h1 align="center">Hexapod Autonomous Platform — Team Autonix</h1>
</p>

<p align="center">
  <a href="#hardware-specification"><img src="https://img.shields.io/badge/Hardware-Hexapod%20v1.0-blue?style=for-the-badge&logo=altiumdesigner" alt="Hardware"></a>
  <a href="#firmware-architecture"><img src="https://img.shields.io/badge/MCU-STM32F411%20(ARM%20Cortex--M4)-00599C?style=for-the-badge&logo=stmicroelectronics" alt="MCU"></a>
  <a href="#hardware-specification"><img src="https://img.shields.io/badge/Actuation-15%C3%97%20Servos%20%2B%20PCA9685-FF6F00?style=for-the-badge" alt="Actuation"></a>
  <a href="LICENSE"><img src="https://img.shields.io/badge/License-MIT-green.svg?style=for-the-badge" alt="License"></a>
</p>

<p align="center">
  <em>An autonomous 6-legged (hexapod) robotic platform engineered for complex terrain navigation, multi-sensor feedback, and precise cube manipulation in the Robotic Design Competition.</em>
</p>

<p align="center">
  <a href="#-mission-tasks--competition-objectives">Mission Objectives</a> •
  <a href="#-hardware-specification">Hardware Specification</a> •
  <a href="#-repository-structure">Repository Structure</a> •
  <a href="#-firmware-architecture">Firmware Architecture</a> •
  <a href="#-getting-started">Getting Started</a>
</p>

---

## 🎯 Mission Tasks & Competition Objectives

The robot is engineered to autonomously execute multi-stage competition challenges using state-machine-driven task management:

*   🕷️ **Hexapod Gait Kinematics**: Dynamic 6-legged tripod and wave gaits optimized for stable omnidirectional locomotion across uneven terrain and obstacles.
*   🛤️ **Line Following**: Multi-channel IR reflectance array feedback ensuring precise path tracking and course alignment.
*   🧱 **Wall Following**: High-speed distance sensor integration for continuous wall-distance regulation and smooth corner navigation.
*   🎨 **Color Detection**: Real-time optical color sensing to categorize targets and dynamically match mission payload requirements.
*   🦾 **Cube Grabbing & Placement**: Dedicated 3-servo robotic arm and custom end-effector mechanism for accurate target acquisition, pick-and-place operations, and precise cube deposition into scoring zones.

---

## ⚙️ Hardware Specification

| Subsystem | Components & Implementation Details |
| :--- | :--- |
| **Main Processing Unit** | STM32F411 (ARM Cortex-M4 @ 100 MHz, FPU, 512KB Flash) |
| **Leg Actuation & Kinematics** | 6 Legs (2 DOF per leg = 12 Servos) for terrain traversal |
| **Manipulator Arm** | 3-Axis Robotic Arm (3 Servos) dedicated to cube acquisition and placement |
| **Servo Control Drivers** | Multi-channel I2C PWM Servo Drivers (PCA9685) powered by a dedicated high-current bus |
| **Line & Wall Sensing** | Multi-channel IR reflectance array + Time-of-Flight / Ultrasonic distance sensors |
| **Color Sensing** | Optical RGB Color Sensor module (I2C/Frequency output interface) |
| **Power Distribution** | Dual-rail PCB layout separating high-noise servo power planes from sensitive MCU logic |

---

## 📂 Repository Structure

```text
.
├── docs/                     # System block diagrams, pinout schedules, and competition rules
│   └── assets/               # CAD renders, kinematic diagrams, and task flowcharts
├── hardware/
│   ├── mechanical/           # SOLIDWORKS models for 6-legged chassis, leg joints, and 3-servo arm
│   └── electronics/          # Altium PCB projects, schematic PDFs, and Gerber manufacturing files
├── firmware/                 # STM32F411 C/C++ source code
│   ├── Core/                 # Main FSM loop, leg kinematics, gait generators, and arm routines
│   └── Drivers/              # Hardware drivers for PCA9685, I2C/SPI sensors, ADC sampling, and timers
├── software/                 # Telemetry logging and leg calibration scripts
├── .gitignore                # Configured for STM32CubeIDE, SOLIDWORKS, and Altium outputs
├── LICENSE                   # Repository license
└── README.md                 # Main documentation
