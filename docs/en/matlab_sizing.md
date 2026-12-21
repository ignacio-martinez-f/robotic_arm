> Spanish version: [../es/matlab_sizing.md](../es/matlab_sizing.md)
> Both files have the same structure; change them together.

# MATLAB sizing study

The study in [projects/matlab_sizing](../../projects/matlab_sizing/) sized the
motors, the reducers and the belts of the 6-DOF arm and declared its safe
working load (SWL): 0.30 kg, total mass hanging from the flange, evaluated 50 mm
from it. This page is the manual; how to run each version is in
[README.md](../../projects/matlab_sizing/README.md).

## The three phases

**Phase 1, workspace** (`phase1_workspace.m`, `fase1_espacio_trabajo.m`).
Samples random joint configurations inside the joint limits (Monte Carlo, seed
`cfg.study.rngSeed`) and computes the reach cloud, the workspace volume and the
maximum reach. For each pose it evaluates six dexterity measures (Yoshikawa
combined, linear and angular, inverse condition number, minimum singular value,
Asada), a radial R-Z cross-section per measure, and the operational volume: the
part of the workspace where the TCP can move at `cfg.study.v_task` in the worst
direction. Inputs: `arm_config.m`, the URDF, the sample count `N`. Outputs: the
pose cloud `.mat` (its `qall` is the input of the next phases) and a text
summary of statistics per measure. The Spanish results are discussed in
[informe_fase1.md](../../projects/matlab_sizing/informe_fase1.md).

**Phase 2, dynamics** (`phase2_dynamics.m`, `fase2_dinamica_perfiles.m`).
Builds a test trajectory whose duration respects the velocity limit and the
design acceleration profile together (`common/traj_time.m`), computes the joint
torque along it with full inverse dynamics (payload attached as rigid bodies by
`common/attach_payload.m`), and compares it with the worst-case envelope over
the Phase 1 cloud: the sizing band. It also compares trapezoidal and S-curve
profiles. Inputs: `arm_config.m` (drivetrain, acceleration profile, tool, SWL),
the Phase 1 cloud through `common/dynamics_cache.m`, the URDF. Outputs: tables
in the console, figures and an animated GIF of the trajectory.

**Phase 3, component selection** (`phase3_component_selection.m`,
`fase3_seleccion_componentes.m`). Computes the payload the arm can carry, the
safety factor of the critical joint (J5), what each acceleration profile buys in
payload, overhang and cycle time, the overhang budget, the operating envelope
per joint, the gearbox service check and the current limit that protects each
reducer, the TCP error from backlash, and the sensitivity to the operating
region. It uses the full mass matrix at the worst pose with all joints
accelerating adversely, a conservative bound (`common/torque_worst.m`). Inputs:
the same as Phase 2 plus the sweeps and profiles of `cfg.study`. Output: tables
and figures in the console session.

## Side studies

`studies/` holds Spanish scripts, part of the thesis. `estudio_bandas_uso_combinada`
and `estudio_bandas_uso_lineal` classify the R-Z cross-section into five usage
bands by quintile, with the combined and the linear Jacobian respectively.
`estudio_j2_90` compares the workspace with J2 limited to 45 degrees and to 90
degrees without touching the URDF. `estudio_trayectorias_referencia` computes a
per-joint dynamic worst case and a circle in space as reference trajectories for
Phase 2. `estudio_j5_accel` prices raising the J5 acceleration from 2.00 to 2.25
rad/s^2. Each saves a `.mat` in `studies/`; the last two read the Spanish Phase 1
cloud.

## The model and the one configuration

`model/build_robot.m` imports `model/ROS2_URDF/arm_no_tool.urdf` (link masses and
inertias, no tool) as a `rigidBodyTree`; the meshes come from the BARC package
`barc_description` and are only drawn. The tool is declared in `arm_config.m` as
a point mass at a distance from the flange (`common/load_terms.m`).

`model/arm_config.m` is the single source of the numbers: motors, gearboxes and
belts, efficiencies, rotor inertias, design acceleration profile, tool, SWL, and
`cfg.study` with every study parameter. Link masses and inertias live in the
URDF, not there.

## The two versions

The English version (`en/`) and the Spanish version (`es/`) run on the same
configuration. They differ only in the Phase 1 sample count `N` (3000 for a quick
demonstration, 100000 for the run the thesis uses) and in presentation: English
figures have titles, Spanish ones do not because captions go in LaTeX. Any other
change is made to both. The helpers in `common/` are shared and in English.
`mlx/` holds the Spanish phases as Live Scripts, a separate copy that does not
read `cfg.study`; the `.m` files are the reference.

## How the results feed BARC

The limits of `arm_config.m` are copied by hand into
`projects/barc/ros2_ws/src/barc_description/urdf/arm.urdf.xacro` (effort and
velocity per joint, from the motor operating point, the reduction and the
efficiency) and into
`projects/barc/ros2_ws/src/barc_moveit_config/config/joint_limits.yaml`
(accelerations that follow the design profile). Both files name the study as the
source of those numbers. The SWL and the rule for it are cited by
`projects/barc/config/tool_ports.yaml`, which points at the section "Carga de
trabajo segura" of [transmisiones.md](../../projects/matlab_sizing/transmisiones.md).

## Where the records are

[`logs/`](../../projects/matlab_sizing/logs/) holds the records of the runs the
thesis cites: the Phase 1 summary of the N = 100000 run and the Phase 2 and 3
runs at SWL 0.30 kg and 0.25 kg (with and without tool reserve). They are never
regenerated. A new run writes its outputs next to the scripts, in `cache/` and in
`studies/`, all ignored by git. The drivetrain decision is in
[transmisiones.md](../../projects/matlab_sizing/transmisiones.md).

## Known limits

- Phase 1 (`phase1_workspace.m`, `fase1_espacio_trabajo.m`) writes the summary
  file (`phase1_summary.txt`, `resumen_fase1.txt`) before it adds the operational
  volume block to the summary text. The block is printed in the console and its
  numbers are saved in `oper` inside the `.mat`, but the text file does not
  contain it.
- Phase 3 prints "the N g are the servo alone" under the gripper-mass sensitivity
  (N is `cfg.toolMass`). `cfg.toolMass` is 0, so the line reads 0 g. What is
  computed is the arm with no tool mass (the URDF has none) plus the payload at
  `cfg.loadOffset`; the sweep rows set the gripper mass to each value of
  `cfg.study.massSweep`.
- The Live Scripts in `mlx/` are a separate copy of the Spanish phases. They do
  not read `cfg.study`: the Phase 2 one sets `posePercent = 0.33`, while
  `cfg.study.posePercent` is 0.25. A change to `cfg.study` does not reach them.
