# 🦾 Robotic Arm ROS 2 Simulation & Dual-Setup Guide

Welcome to the repository! This project implements a dual-target architecture where robot control logic (`task1.c`) is shared directly between our ROS 2 simulation environment and our STM32 physical hardware project.

---

## 📋 Repository Structure & Architecture

Our repository tracks only the raw package sources (`src/`), ensuring clean separation between ROS simulation dependencies and hardware-agnostic control tasks:

* **`src/sample/`**: Contains our ROS 2 package (`launch/`, `meshes/`, `assem1/`, `simulation_main.c`, and `tasks.c`).
* **`task1.c`**: Pure hardware-agnostic control logic shared directly with our STM32CubeIDE project.

---

## 🚀 Step-by-Step Setup & Running Guide

### 1. Environment Prerequisite (WSL2 / Ubuntu)
If you are working on Windows, make sure you have WSL2 with Ubuntu installed, along with ROS 2 Jazzy and Gazebo.

### 2. Workspace Setup
Create your local ROS 2 workspace and clone the repository directly into your `src/` folder by running these commands in your terminal:

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone <YOUR_GITHUB_REPOSITORY_URL> .
