# 🕷️ Hexapod Robot ROS 2 Jazzy Simulation & Dual-Target Setup Guide

Welcome to the official repository for our robotic arm control and simulation project! This repository is built using a **dual-target architecture**: our core hardware-agnostic control logic (`task1.c`) is written in pure C and shared directly between our **ROS 2 / Gazebo simulation environment** and our **STM32 embedded firmware project**.

Because this repository tracks only the raw source files inside `ros2_ws/src/` (excluding build artifacts like `build/`, `install/`, and `log/`), follow this complete guide to set up your Linux environment, install ROS 2 Jazzy and Gazebo Harmonic, build the workspace, and run the simulation from scratch.

---

## 📋 System Requirements & Architecture

* **Host OS:** Windows 10 (Version 2004+) or Windows 11
* **Linux Subsystem:** WSL2 running **Ubuntu 24.04 LTS (Noble Numbat)**
* **Middleware:** ROS 2 Jazzy Jalisco
* **Physics & Rendering Engine:** Gazebo Harmonic
* **Hardware Target:** STM32 Microcontroller (via STM32CubeIDE)

---

## 📂 Repository Directory Structure

Your local cloned repository already includes the `ros2_ws/` directory structure:

```text
<YOUR_LOCAL_REPO>/
└── ros2_ws/
    └── src/
        └── sample/
            ├── assem1/            # Robot URDF descriptions & joint definitions
            ├── launch/            # Python launch scripts (sim.launch.py)
            ├── meshes/            # 3D CAD STL/DAE mesh files for links
            ├── src/
            │   ├── simulation_main.c  # ROS 2 node publisher & Gazebo PWM bridge
            │   └── task1.c            # Core hardware-agnostic robot control logic
            ├── include/
            │   └── tasks.h            # Shared function declarations
            ├── CMakeLists.txt
            └── package.xml
```

---

## 🛠️ Step 1: Set Up Ubuntu 24.04 on Windows (WSL2)

If you do not have Linux installed yet, Windows Subsystem for Linux (WSL2) allows you to run Ubuntu natively alongside Windows without dual-booting.

1. Click the Windows Start menu, type **PowerShell**, right-click **Windows PowerShell**, and select **Run as Administrator**.
2. Run the following command to install WSL2 with Ubuntu 24.04:
   ```powershell
   wsl --install -d Ubuntu-24.04
   ```
3. **Restart your computer** when prompted to finalize the virtualization kernel setup.
4. After rebooting, an Ubuntu terminal window will open automatically. Create a **Linux username** and **password** (note: characters will not appear on screen while typing your password).
5. Update your newly installed Ubuntu system packages:
   ```bash
   sudo apt update && sudo apt upgrade -y
   ```

---

## 🌐 Step 2: Configure System Locales & Repositories

ROS 2 requires UTF-8 locale support and access to the Ubuntu `universe` repository. Run these commands inside your Ubuntu terminal:

```bash
# 1. Install locale and repository management utilities
sudo apt update && sudo apt install -y locales software-properties-common curl

# 2. Generate and set UTF-8 locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

# 3. Enable the Ubuntu Universe repository
sudo add-apt-repository universe -y
```

---

## 🤖 Step 3: Install ROS 2 Jazzy Jalisco

Add the official ROS 2 GPG security key and package repository, then install the full desktop suite along with the `colcon` build tools:

```bash
# 1. Download the ROS 2 GPG keyring
sudo curl -sSL [https://raw.githubusercontent.com/ros/rosdistro/master/ros.key](https://raw.githubusercontent.com/ros/rosdistro/master/ros.key) -o /usr/share/keyrings/ros-archive-keyring.gpg

# 2. Add the ROS 2 repository to your APT sources
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] [http://packages.ros.org/ros2/ubuntu](http://packages.ros.org/ros2/ubuntu) $(. /etc/os-release && echo$UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

# 3. Update package indexes and install ROS 2 Jazzy Desktop + build tools
sudo apt update && sudo apt upgrade -y
sudo apt install -y ros-jazzy-desktop python3-colcon-common-extensions ros-jazzy-ament-package python3-rosdep
```
## 🎮 Step 4: Install Gazebo Harmonic & ROS-Gazebo Bridge

ROS 2 Jazzy pairs officially with **Gazebo Harmonic**. Install the simulator and the `ros_gz` bridge packages required to pass joint commands and sensor data between ROS 2 and Gazebo:

```bash
# Install the ROS 2 Jazzy <-> Gazebo Harmonic integration meta-package
sudo apt update
sudo apt install -y ros-jazzy-ros-gz
```

**Verify Gazebo Installation:**
Test that Gazebo opens properly with WSLg graphics acceleration:
```bash
source /opt/ros/jazzy/setup.bash
gz sim
```
*(Close the Gazebo startup window once you confirm it launches properly).*

---

## 🏗️ Step 5: Navigate to Your Local Repository & Build

Since your local cloned repository already contains the `ros2_ws/` folder, you do **not** need to create a new workspace. Simply navigate into your local repository's `ros2_ws` folder, install any missing dependencies via `rosdep`, and build using `colcon`.

*(Tip: In WSL2, Windows drives like `C:\` are accessible under `/mnt/c/`. For example, `C:\Users\YourName\Documents\RepoName` is `/mnt/c/Users/YourName/Documents/RepoName`.)*

```bash
# 1. Navigate to the ros2_ws folder inside your local repository
cd <PATH_TO_YOUR_LOCAL_REPO>/ros2_ws

# 2. Initialize and update rosdep (skip 'sudo rosdep init' if already run previously)
sudo rosdep init
rosdep update
rosdep install --from-paths src --ignore-src -r -y

# 3. Source the ROS 2 Jazzy environment
source /opt/ros/jazzy/setup.bash

# 4. Build the 'sample' package with symlink installation enabled
colcon build --packages-select sample --symlink-install --cmake-args "-DPYTHON_EXECUTABLE=/usr/bin/python3"
```

**Expected Output:**
```text
Starting >>> sample
Finished <<< sample [12.4s]

Summary: 1 package finished [12.7s]
```

> **Why `--symlink-install`?** Using `--symlink-install` links your Python launch scripts and URDF files directly into the `install/` directory so edits take effect immediately. However, whenever you modify C source files (`task1.c` or `simulation_main.c`), you must re-run `colcon build --packages-select sample --symlink-install`.

---

## 🚀 Step 6: Running the Simulation

To run the physics simulation and execute the C controller node simultaneously, open **two separate Ubuntu (WSL2) terminal windows**.

### Terminal 1: Launch Gazebo & Load the Robot Model
This terminal starts the Gazebo physics world, spawns the robot arm URDF, and starts the ROS-Gazebo parameter bridges:

```bash
cd <PATH_TO_YOUR_LOCAL_REPO>/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch sample sim.launch.py
```
> *Wait until the Gazebo GUI opens and your 3D robot arm renders in the scene.*

### Terminal 2: Run the C Controller Node
Open a second Ubuntu terminal window to execute the compiled controller node (`move_arm_c`), which runs the logic inside `task1.c`:

```bash
cd <PATH_TO_YOUR_LOCAL_REPO>/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run sample move_arm_c
```
> *You will see the robot arm joints actuate inside Gazebo according to the PWM sequences defined in `task1.c`.*

---

## 🔄 Optional: Auto-Source ROS 2 in Every New Terminal

To avoid typing `source /opt/ros/jazzy/setup.bash` every time you open a new Ubuntu terminal, add it to your `~/.bashrc` profile:

```bash
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

---

## 🛠️ Troubleshooting Common Issues

| Issue / Error Message | Cause | Fix |
| :--- | :--- | :--- |
| **`ros2: command not found`** | The ROS 2 environment is not sourced in the active terminal. | Run `source /opt/ros/jazzy/setup.bash` |
| **`Package 'sample' not found`** | The workspace overlay (`install/setup.bash`) is not sourced, or the package hasn't been built yet. | Navigate to `ros2_ws`, run `colcon build --packages-select sample --symlink-install`, then run `source install/setup.bash` |
| **`ModuleNotFoundError: No module named 'ament_package'`** | Python packaging tools for ROS 2 are missing. | Run `sudo apt install -y ros-jazzy-ament-package python3-colcon-common-extensions` |
| **Gazebo window opens completely black or crashes** | GPU acceleration / WSLg rendering conflict. | Run `export LIBGL_ALWAYS_SOFTWARE=1` in Terminal 1 before running `ros2 launch sample sim.launch.py` |
| **Changes in `task1.c` don't show up in simulation** | C code must be recompiled after edits. | Re-run `colcon build --packages-select sample --symlink-install` inside `ros2_ws` |
