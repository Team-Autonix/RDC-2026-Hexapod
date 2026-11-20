<div align="center">

# ⚙️ Mechanical Subsystem & CAD Architecture

*Comprehensive 3D CAD assemblies, parametric models, manufacturing exports, and structural documentation for the autonomous hexapod and robotic arm platform.*

[![CAD Software](https://img.shields.io/badge/CAD-SolidWorks-blue?style=flat-square&logo=awesomewm)](https://www.solidworks.com)
[![Exports](https://img.shields.io/badge/Formats-STEP%20%7C%20STL%20%7C%20SLDPRT-orange?style=flat-square)]()
[![Status](https://img.shields.io/badge/Build-Active%20Assembly-brightgreen?style=flat-square)]()

</div>

---

## 📐 Overview

<img src="Preview/full_chassis.png" alt="Full Chassis 3D Assembly Preview" width="380" align="right" style="margin-left: 20px; margin-bottom: 10px; border-radius: 8px; border: 1px solid #30363d;" />

The mechanical engineering division handles the physical structural integrity, kinematics, and rapid manufacturing deliverables of the robot. All assemblies and parts are designed parametrically in **SolidWorks**, ensuring seamless assembly motion studies, stress analysis, and precise multi-axis alignment.

To maintain a clean repository and separate source files from manufacturing deliverables, every module features a dedicated `exports/` folder containing standardized **STEP** (CAD interchange) and **STL** (3D printing mesh) files.

<br clear="right"/>

---

## 📂 Directory Structure

```text
mechanical/
├── full_chassis/         # Main structural frame plates, electronics decks, and standoffs
│   └── exports/          # Downstream deliverables (step/ and stl/)
├── leg/                  # 3-DOF articulated leg sub-assemblies, links, and foot pads
│   └── exports/          # Downstream deliverables (step/ and stl/)
├── arm/                  # Robotic arm joints, brackets, and custom gripping end-effectors
│   └── exports/          # Downstream deliverables (step/ and stl/)
├── common/               # Shared standard components, metric fasteners, and brackets
│   └── exports/          # Downstream deliverables (step/ and stl/)
└── preview/              # Visual renders and 3D preview snapshots (e.g., full_chassis.png)
