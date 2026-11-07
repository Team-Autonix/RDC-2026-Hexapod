<div align="center">

# 🤖 Hardware System Architecture & Documentation

*Comprehensive mechanical assemblies, 3D printable meshes, standardized STEP/STL exports, and electronics system documentation for the autonomous hexapod and robotic arm platform.*

[![GitHub Repo Status](https://img.shields.io/badge/Status-Active%20Development-brightgreen?style=flat-square)](https://github.com/Team-Autonix/rdc-2026-robot)
[![CAD Software](https://img.shields.io/badge/CAD-SolidWorks-blue?style=flat-square&logo=awesomewm)](https://www.solidworks.com)
[![Platform](https://img.shields.io/badge/Platform-Autonomous%20Robot-orange?style=flat-square)]()

[Mechanical Subsystem](#-1-mechanical-subsystem) • [Electronics Subsystem](#-2-electronics-subsystem) • [Design Rules](#-hardware-design--contribution-guidelines)

</div>

---

## 🛠️ Hardware Overview

The hardware architecture of our autonomous robot is divided into two primary disciplines: **Mechanical Engineering** (chassis structural integrity, 3-DOF leg kinematics, robotic arm mechanisms, SolidWorks source files, and manufacturing-ready exports) and **Electronics Engineering** (system architecture, circuit design, block diagrams, and wiring previews).

```text
hardware/
├── electronics/          # Circuit documentation, system schematics, block diagrams, and preview images
│   ├── doc/              # Detailed technical documentation, datasheets, and circuit breakdowns
│   ├── preview/          # Circuit diagrams, block schematics, and hardware setup previews
│   └── README.md         # Master electronics system specifications and component breakdown
└── mechanical/           # 3D CAD models, SolidWorks assemblies, and manufacturing exports
    ├── full_chassis/       # Main body chassis plates, battery mounts, and structural standoffs
    │   └── exports/        # Downstream manufacturing deliverables (step/ and stl/)
    ├── leg/                # 3-DOF articulated leg sub-assemblies, links, and specialized foot pads
    │   └── exports/        # Downstream manufacturing deliverables (step/ and stl/)
    ├── arm/                # Robotic arm assemblies, joint brackets, and custom end-effectors
    │   └── exports/        # Downstream manufacturing deliverables (step/ and stl/)
    └── common/             # Shared standard components, fasteners, servo motors, and brackets
        └── exports/        # Downstream manufacturing deliverables (step/ and stl/)
