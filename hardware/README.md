<div align="center">

# Hardware System Architecture & Documentation

*Comprehensive mechanical assemblies, 3D printable meshes, STEP exports, and electronics system documentation for the autonomous robot.*

[Mechanical Subsystem](#1-mechanical-subsystem-mechanical) • [Electronics Subsystem](#2-electronics-subsystem-electronics) • [Design Rules](#hardware-design--contribution-guidelines)

</div>

---

## Hardware Overview

The hardware system is divided into two primary disciplines: **Mechanical Engineering** (chassis design, leg/arm kinematics, SolidWorks sources, and standardized `exports` for manufacturing) and **Electronics Engineering** (system architecture, circuit documentation, block diagrams, and visual previews).

```text
hardware/
├── electronics/          # Circuit documentation, system schematics, block diagrams, and preview images
│   ├── doc/              # Detailed technical documentation, datasheets, and circuit breakdowns
│   ├── preview/          # Circuit diagrams, block schematics, and hardware setup previews
│   └── README.md         # Master electronics system specifications and component breakdown
└── mechanical/             # 3D CAD models, SolidWorks assemblies, and manufacturing exports
    ├── full_chassis/       # Main body chassis plates, battery mounts, and standoffs
    │   └── exports/        # Downstream deliverables (step/ and stl/)
    ├── leg/                # 3-DOF articulated leg sub-assemblies, links, and foot pads
    │   └── exports/        # Downstream deliverables (step/ and stl/)
    ├── arm/                # Robotic arm assemblies, brackets, and end-effectors
    │   └── exports/        # Downstream deliverables (step/ and stl/)
    └── common/             # Shared standard components, fasteners, motors, and brackets
        └── exports/        # Downstream deliverables (step/ and stl/)
