# Robotic Arm

Repository for the robotic arm project (Mechanical Engineering thesis).
Monorepo grouping the subprojects of the system.

## Structure

- `common/` — code shared across subprojects (e.g. the arm URDF model).
- `projects/`
  - `test_bench/` — single-motor test bench (NEMA digital twin): firmware + ROS2 control.
  - `simulator/` — simulator for parameter identification (in progress).
  - `arm_control/` — full arm control (future).
- `scripts/` — launch scripts, organized per package (`common/`, `test_bench/`, …).
- `config/` — external paths and network values, organized per package. The one
  place to configure a clone (see `config/README.md`).
- `dependencies/` — external dependency declarations (third-party code is NOT vendored).
- `docs/` — supporting documentation (BOM, PCB, diagrams).

## External dependencies

This repo does not include third-party code (e.g. the micro-ROS agent).
See `dependencies/README.md` for installation.
