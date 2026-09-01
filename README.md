# Robotic Arm

Repository for the robotic arm project (Mechanical Engineering thesis).
Monorepo grouping the subprojects of the system.

## Structure

- `common/` — code shared across subprojects (e.g. the arm URDF model).
- `projects/`
  - `test_bench/` — single-motor test bench (NEMA digital twin): firmware + ROS2 control.
  - `simulator/` — digital twin of the arm (Gazebo + MoveIt2) and its application layer.
  - `arm_control/` — full arm control (future).
- `scripts/` — launch scripts, organized per package (`common/`, `test_bench/`, …).
- `config/` — external paths and network values, organized per package. The one
  place to configure a clone (see `config/README.md`).
- `docs/` — supporting documentation (BOM, PCB, diagrams).

Each subproject declares its own external dependencies in
`projects/<name>/dependencies.md`.

## External dependencies

Third-party code and toolchains (the micro-ROS agent, ESP-IDF, Pico SDK) are not
vendored. Each subproject lists what it needs and how to obtain it in its own
`dependencies.md` — e.g. `projects/test_bench/dependencies.md`.

## Using a single subproject

You do not need the whole repo to work on one subproject. A sparse checkout
materializes only the shared parts plus the one you pick:

    git clone --filter=blob:none --sparse <repo-url> robotic_arm
    cd robotic_arm
    git sparse-checkout set common scripts config docs projects/test_bench

Then run `./scripts/bootstrap.sh` and follow that subproject's
`dependencies.md`. (`common/`, `scripts/`, and `config/` hold the shared code,
tooling, and configuration referenced by every subproject.)
