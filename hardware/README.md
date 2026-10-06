<div align="center">

# Hardware System Architecture & Documentation

*Comprehensive mechanical assemblies, 3D printable meshes, 2D vector profiles, and electronics system documentation for the autonomous hexapod robot.*

[Mechanical Subsystem](#1-mechanical-subsystem-mechanical) • [Electronics Subsystem](#2-electronics-subsystem-electronics) • [Design Rules](#hardware-design--contribution-guidelines)

</div>

---

## Hardware Overview

The hardware system is divided into two primary disciplines: **Mechanical Engineering** (chassis design, leg kinematics, 3D printing STL files, and 2D DXF laser cutting profiles) and **Electronics Engineering** (system architecture, circuit documentation, block diagrams, and visual previews).

```text
hardware/
├── electronics/            # Circuit documentation, system schematics, block diagrams, and preview images
│   ├── doc/                # Detailed technical documentation, datasheets, and circuit breakdowns
│   ├── preview/            # Circuit diagrams, block schematics, and hardware setup previews
│   └── README.md           # Master electronics system specifications and component breakdown
└── mechanical/             # 3D CAD models, STL meshes, DXF profiles, and render previews
    ├── full_chassis/       # Main body chassis plates, battery mounts, and standoffs
    └── leg/                # 3-DOF articulated leg links, joint brackets, and foot pads
