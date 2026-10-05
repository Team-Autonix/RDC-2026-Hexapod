<div align="center">

# Hexapod Autonomous Platform — Team Autonix

[![Hardware Status](https://img.shields.io/badge/Hardware-Hexapod%20v1.0-blue?style=for-the-badge&logo=altiumdesigner)](hardware/)
[![Firmware](https://img.shields.io/badge/MCU-STM32F411%20(ARM%20Cortex--M4)-00599C?style=for-the-badge&logo=stmicroelectronics)](firmware/)
[![Architecture](https://img.shields.io/badge/Actuation-18%C3%97%20Servos%20%2B%20PCA9685-FF6F00?style=for-the-badge)](hardware/)
[![License](https://img.shields.io/badge/License-MIT-green.svg?style=for-the-badge)](LICENSE)

*An autonomous 6-legged (hexapod) robotic platform designed for complex terrain navigation, multi-sensor feedback, and object manipulation in the Robotic Design Competition.*

[System Architecture](#system-architecture) • [Mission Tasks](#mission-tasks--competition-objectives) • [Hardware Specification](#hardware-specification) • [Firmware Architecture](#firmware-architecture) • [Getting Started](#getting-started)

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

## System Architecture
