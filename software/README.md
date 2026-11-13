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

```
Restart your computer if prompted, then launch your Ubuntu terminal to configure your username and password.

### 2. Install ROS 2 Jazzy Jalisco
Open your Ubuntu terminal and run the following commands to configure repositories and install ROS 2 Jazzy Desktop:
```bash
sudo apt update && sudo apt install -y curl software-properties-common
sudo add-apt-repository universe

# Add ROS 2 GPG key & repository
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

# Install ROS 2 Jazzy Desktop and build tools
sudo apt update && sudo apt install -y ros-jazzy-desktop python3-colcon-common-extensions ros-jazzy-ament-package
```

### 3. Install Gazebo Harmonic
ROS 2 Jazzy is officially paired with **Gazebo Harmonic**. Install it along with the ROS-Gazebo bridge integration packages:
```bash
sudo apt update
sudo apt install -y ros-jazzy-ros-gz
```
Verify the installation by running:
```bash
source /opt/ros/jazzy/setup.bash
gz sim
```

### 4. Clone the Repository & Workspace Setup
Create your local ROS 2 workspace and clone the repository directly into your `src/` folder:
```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone <YOUR_GITHUB_REPOSITORY_URL> .
```

### 5. Build the Package
Compile the package using `colcon` with symlink installation enabled so script or model changes apply live:
```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select sample --symlink-install
```

### 6. Running the Simulation
To run and control the simulation, open **two separate terminal windows** in your WSL2/Ubuntu environment:

* **Terminal 1: Launch Gazebo & Robot Description**
  ```bash
  cd ~/ros2_ws
  source /opt/ros/jazzy/setup.bash
  source install/setup.bash
  ros2 launch sample sim.launch.py
  ```

* **Terminal 2: Run the Controller Node**
  ```bash
  cd ~/ros2_ws
  source /opt/ros/jazzy/setup.bash
  source install/setup.bash
  ros2 run sample move_arm_c
  ```

> **Note:** Whenever you modify control algorithms or joint logic inside `task1.c`, remember to re-run `colcon build --packages-select sample --symlink-install` before testing in Gazebo!
