<div align="center">

# Hexapod Leg Subsystem CAD & Fabrication Specifications

*Mechanical designs, 3D printing STL models, and 2D DXF vector profiles for the 3-DOF articulated leg assembly.*

</div>

---

## Visual Preview

<div align="center">

<!-- Replace preview.png with your actual CAD render filename inside hardware/mechanical/leg/assets/ -->
<img src="assets/leg_preview.png" alt="Hexapod Leg 3D CAD Preview" width="600"/>

*Figure 1: 3D CAD Assembly Render of the 3-DOF Hexapod Leg Mechanism.*

</div>

---

## Directory Structure

```text
hardware/mechanical/leg/
├── assets/                 # CAD renders, kinematic motion previews, and explosion diagrams
├── dxf/                    # 2D vector profiles for laser cutting acrylic/sheet components (.DXF)
├── sldprt/                 # SOLIDWORKS native part & assembly files (.SLDPRT, .SLDASM)
├── stl/                    # 3D printable meshes for joints, links, and mounts (.STL)
└── README.md               # Leg subsystem documentation and manufacturing parameters
