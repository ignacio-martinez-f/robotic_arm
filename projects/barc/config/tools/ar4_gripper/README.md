# ar4_gripper — the AR4 servo gripper, adapted to BARC

The 3D model of the tool `ar4_gripper` (its sheet is `../ar4_gripper.yaml`):
`ar4_gripper.urdf` and the meshes of its parts in `meshes/` (STL, millimetres),
for BARC's 3D view, MoveIt's collisions and the simulator. A new installation
gets this folder in its tool library with the sheet.

## Credits

**Original design:** "AR4 Robot Servo Gripper" by **chris-annin** (Chris Annin,
Annin Robotics), Thingiverse thing 5461202,
<https://www.thingiverse.com/thing:5461202>, licensed under the
**Creative Commons Attribution** license (CC BY).

**Adaptation to BARC:** Ignacio Martínez & Sebastián Weith, 2026. The adapted
model is distributed under the same terms: credit the original design to
chris-annin and the adaptation to its authors.

## Differences from the original

- **The base** bolts straight to BARC's M6 wrist flange: 4 × M3 on a 15 mm
  radius at 0/90/180/270°, inside the tray. The original has the AR4's 4 × M3
  in a line; no adapter plate is needed.
- **The drive**: a pinion on the servo's shaft and a rack built into jaw 1,
  instead of the original lever and pin. The opening is linear in the servo's
  angle: 2.12° per millimetre (module 1.5, 18 teeth).
- **The idler gear**, which mirrors jaw 2, drawn again with a profile shift
  of +0.45: the original's contact ratio was 0.83–0.93 (below 1); the new one
  meshes at 1.11–1.21.
- **The teeth** of the gears and racks widened to 10.5 mm, for the load
  across the printed layers.
- **Clearances for printing** on every part that slides.
- **The travel**: 0–29 mm of opening (14.5 mm a jaw); beyond it the jaws meet
  the carriage.
- **The inscription** "AR4" on the carriage reads "BARC".
- **The servo** is a DS3218MG instead of the DS3225: same body and mounting
  ears, no change to the parts.

## The model

- Root `ar4_gripper_base` on the face of the flange, +x out of it, as the
  arm's `end_efector`; no `tcp` link (the sheet's `mount` gives the TCP).
- `ar4_gripper_jaw_1_joint`: prismatic, 0 to 0.0145 m, half the sheet's `jaw`
  output (`joint: {per_unit: 0.0005}`); `ar4_gripper_jaw_2_joint` mimics it.
- Masses and inertias computed from the printed parts (148 g in all).
- **The servo is a box of its size** (20.2 × 54.7 × 45.4 mm, ears included),
  not its mesh: the servo's 3D model is its maker's and is not redistributed
  here. The model the authors use locally has the mesh; the box is the same
  envelope for collisions.
- **The jaws collide as boxes**, 16.9 × 13.3 × 20.9 mm each: the bounding box
  of the finger, the part of the jaw beyond the body's front face (x 46.75 to
  63.7 mm), which is all of a jaw that can touch a part. They are drawn with
  their meshes. A box against a part costs the simulator less than a mesh
  (see [`barc_gazebo`](../../../../../docs/en/packages/barc_gazebo.md),
  "Performance"), and it holds the whole finger, so MoveIt plans no closer
  than with the mesh. The body keeps its meshes: it touches nothing.
- Generated from the authors' CAD (cadquery) by `export_urdf.py`, the authors'
  own tool, which is not in this repository; the printable files are kept with
  that project, not here.
