> Versión en español: [README.es.md](README.es.md)

# MATLAB sizing study

This study sized the motors, the reducers and the belts of the 6-DOF arm, and
declared its safe working load (SWL, 0.30 kg at 50 mm from the flange). It runs
in three phases (workspace, dynamics, component selection) plus a few side
studies. The manual page is [docs/en/matlab_sizing.md](../../docs/en/matlab_sizing.md)
([Spanish](../../docs/es/matlab_sizing.md)); the drivetrain record is
[transmisiones.md](transmisiones.md) (Spanish) and the Phase 1 report is
[informe_fase1.md](informe_fase1.md) (Spanish).

Requirements: MATLAB R2025a with the Robotics System Toolbox and the Statistics
and Machine Learning Toolbox.

## Folders

```
model/       the arm model and the one configuration
               arm_config.m          motors, reductions, design acceleration, payload and
                                     every study parameter (cfg.study)
               build_robot.m         imports the URDF; meshes are only drawn
               update_urdf_masses.m  maintenance: writes measured masses into the study URDF
               ROS2_URDF/arm_no_tool.urdf   link masses and inertias
common/      the seven helpers shared by both versions (English)
en/          English version: setup_project, phase1_workspace, phase2_dynamics,
             phase3_component_selection
es/          Spanish version: setup_proyecto, fase1_espacio_trabajo,
             fase2_dinamica_perfiles, fase3_seleccion_componentes
studies/     side studies (Spanish); they read the Spanish Phase 1 cloud
mlx/         the three Spanish phases as Live Scripts
logs/        records of the runs the thesis cites
```

The meshes come from `projects/barc/ros2_ws/src/barc_description` and are used
for drawing only. Masses and inertias come from `model/ROS2_URDF/arm_no_tool.urdf`.

## How to run

English version (demonstration, N = 3000, about 10 s of sampling). Each phase
sets up its own path. Run them in order:

```matlab
>> run en/phase1_workspace.m
>> run en/phase2_dynamics.m
>> run en/phase3_component_selection.m
```

Spanish version (the thesis run, N = 100000). Set up the path once per session,
then run the phases from `es/`:

```matlab
>> run es/setup_proyecto.m
>> run es/fase1_espacio_trabajo.m
>> run es/fase2_dinamica_perfiles.m
>> run es/fase3_seleccion_componentes.m
```

The Spanish phases stop if `setup_proyecto` was not run. The side studies in
`studies/` also need `setup_proyecto`, and the ones that read the pose cloud
(`estudio_trayectorias_referencia`, `estudio_j5_accel`) need the Spanish
Phase 1 first.

## What each phase produces

All of these are generated files, ignored by git.

| Step | Output | Where |
|---|---|---|
| Phase 1 | pose cloud `.mat` (`workspace_data.mat` in English, `datos_fase1.mat` in Spanish) and the summary `.txt` (`phase1_summary.txt`, `resumen_fase1.txt`) | next to the script, in `en/` or `es/` |
| Phase 2 | animated GIF of the test trajectory (`phase2_trajectory.gif`, `fase2_trayectoria.gif`), if `cfg.study.exportGif` is true | next to the script |
| `common/dynamics_cache.m`, called by Phases 2 and 3 | dynamic precomputation over the pose cloud, one file per cloud | `cache/` |
| Studies | one `.mat` per study | `studies/` |

Phases 2 and 3 print their tables to the console. The helpers in `common/` are
in English, so a Spanish run prints the dynamics-cache progress lines in English.

## Shared numbers and differences between versions

Every number is in `model/arm_config.m`: the drivetrain, the motors, the design
acceleration profile, the payload and SWL, and `cfg.study` (random seed, task
velocity, joint-limit overrides, trajectory drawing, safety-factor targets,
mass and offset sweeps, acceleration profiles, zone percentiles). Both versions
read them from there, so they cannot drift apart.

The only number that differs is the sample count `N` of Phase 1:

| Version | N | Purpose |
|---|---|---|
| English | 3000 | quick demonstration |
| Spanish | 100000 | the run the thesis uses; it gives a more conservative worst-case set for Phases 2 and 3 |

The presentation differs too: English figures have titles; Spanish figures have
none, because their captions are written in LaTeX. Output file names and console
text are per language.

## Records in `logs/`

These are the records of the runs the thesis cites. They are data and are never
regenerated.

| File | What it is |
|---|---|
| `resumen_fase1.txt` | Phase 1 summary of the run with N = 100000 (informe_fase1.md follows it) |
| `fase2_swl300_2026-09-09.log`, `fase3_swl300_2026-09-09.log` | Phases 2 and 3 at the declared SWL of 0.30 kg, with no tool reserve (tool 0 g) |
| `fase2_sin_reserva_2026-09-09.log`, `fase3_sin_reserva_2026-09-09.log` | Phases 2 and 3 with no tool reserve (tool 0 g) at SWL 0.25 kg |
| `fase2_transmision_final_swl250_2026-09-05.log`, `fase3_transmision_final_swl250_2026-09-05.log` | final transmission, SWL 0.25 kg, 76 g tool reserve at 15 mm |
| `fase3_transmision_final_2026-09-05.log` | final transmission, 76 g tool reserve, SWL 0.45 kg (J5 safety factor below 1, capacity 0.329 kg at 50 mm) |

## Live Scripts

`mlx/` holds the Spanish phases as Live Scripts. They are a separate copy: they
do not read `cfg.study`, and their Phase 2 draws the arm at `posePercent` 0.33.
The `.m` files in `es/` are the reference.
