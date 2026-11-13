# 🦾 Robotic Arm ROS 2 Jazzy Simulation & Dual-Target Setup Guide

Welcome to the repository! This project implements a dual-target architecture where robot control logic (`task1.c`) is shared directly between our ROS 2 simulation environment and our STM32 physical hardware project.

---

## 📋 Repository Structure & Architecture

Our repository tracks only the raw package sources (`src/`), ensuring clean separation between ROS simulation dependencies and hardware-agnostic control tasks:

* **`src/sample/`**: Contains our ROS 2 package (`launch/`, `meshes/`, `assem1/`, `simulation_main.c`, and `tasks.c`).
* **`task1.c`**: Pure hardware-agnostic control logic shared directly with our STM32CubeIDE project.

---

## 🚀 Step-by-Step Setup & Running Guide

### 1. Set Up Ubuntu 24.04 on Windows (WSL2)
If you are working on a fresh Windows machine, open **PowerShell** as **Administrator** and run:
```bash
wsl --install -d Ubuntu-24.04
