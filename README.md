> Versión en español: [README.es.md](README.es.md)

# Robotic Arm

A self-built 6-degree-of-freedom robotic arm, from the sizing of its motors to
the program that drives it. The repository holds four projects: **BARC**, the
ROS 2 program that drives the arm and its digital twin, with the firmware of
the arm's two boards; the **MATLAB study** that sized motors, reducers and
belts; the **test bench** where the control loop was first tried on one motor;
and the **probe tower** that measures the built arm against its model.

![BARC running the example routine in the simulator](docs/media/barc_routine_en.gif)

## Try it

On Ubuntu 24.04, with no arm at hand, the simulator is enough:

```bash
git clone https://github.com/ignacio-martinez-f/robotic_arm.git robotic_arm
cd robotic_arm
./projects/barc/scripts/install.sh                   # checks, installs what is missing, builds
./projects/barc/scripts/launch_barc.sh --port sim    # the operator's window and the simulator
./projects/barc/scripts/stop.sh                      # brings it all down
```

What each step does, the first run on the real arm and what to do when the
installer stops are in
[`docs/en/barc/getting_started.md`](docs/en/barc/getting_started.md).

## The manual

The manual is in [`docs/`](docs/), in English ([`docs/en/index.md`](docs/en/index.md))
and in Spanish ([`docs/es/index.md`](docs/es/index.md)), file for file. Each
page answers one question; these are the usual first ones:

| I want to | Page |
|---|---|
| install BARC and run it for the first time | [`barc/getting_started.md`](docs/en/barc/getting_started.md) |
| understand how the nodes are organised | [`barc/architecture.md`](docs/en/barc/architecture.md) |
| write a routine | [`barc/routines_guide.md`](docs/en/barc/routines_guide.md) |
| run BARC from a terminal, with no screen | [`barc/terminal.md`](docs/en/barc/terminal.md) |
| describe a tool, or write the node of one | [`barc/tools.md`](docs/en/barc/tools.md), [`packages/barc_tool_sdk.md`](docs/en/packages/barc_tool_sdk.md) |
| read what one package does | [`packages/`](docs/en/packages/), one page per package |
| build, flash and understand the firmware | [`firmware/overview.md`](docs/en/firmware/overview.md) |
| see how the arm was sized | [`matlab_sizing.md`](docs/en/matlab_sizing.md) |
| know the rules the code and its comments follow | [`conventions.md`](docs/en/conventions.md) |
| clone the repository, or take one project alone | [`repository.md`](docs/en/repository.md) |

## Where things are

```
projects/
  barc/              BARC, the program that drives the arm
    ros2_ws/src/       its 21 ROS 2 packages (barc_*, plus arm_interfaces)
    firmware/          the arm's two boards: central (ESP32-P4) and node (RP2040)
    scripts/           install, launch, stop, the terminal commands
    config/            machine and link settings, example tools and routines
  matlab_sizing/     the MATLAB study that sized motors, reducers and belts
  test_bench/        the one-motor bench: firmware, ROS 2 workspace, scripts
  probe_tower/       the probe tower: firmware, ROS 2 package, data for BARC
docs/
  en/  es/           the manual, in English and in Spanish
  archive/           plans of finished work, kept as a record
CHANGELOG.md         what each version adds
```

Every folder with code has a short `README.md` that says what it holds and
points at its page of the manual. Inside a package, the node's main file opens
with what the node is for, what it reads and publishes, and where each of its
parts is.

Code, comments and names are in English. The program speaks English and
Spanish to the operator: `barc_translator` and the interface's texts take care
of that.

BARC's own data (taught routines, tools, gamepad profiles, this arm's base
correction) is not in the repository: it lives in `~/.local/share/barc/` on each
machine.

## License and versions

Copyright 2026 Ignacio Martínez & Sebastián Weith. The arm's mechanical
design and 3D models are by Sebastián Weith; the software, firmware and
electronics by Ignacio Martínez.

Free to use, study and modify for any **noncommercial** purpose, always
crediting the authors. Commercial use needs a separate license from both.

- **Software** (source code, scripts, configuration, robot descriptions,
  firmware and the MATLAB code) under the
  [PolyForm Noncommercial License 1.0.0](LICENSE).
- **Documentation and 3D models** (the documents of `docs/` and the `*.stl`
  meshes) under [CC BY-NC-SA 4.0](LICENSES/CC-BY-NC-SA-4.0.txt).

Up to 2026-12-18 the repository was under Apache-2.0 and CC BY 4.0.
[`NOTICE`](NOTICE) says exactly what falls under each license, what they do
not cover, the exception for the commercial motors' geometry inside the
meshes, and the third-party code. To cite the work, see
[`CITATION.cff`](CITATION.cff).

Versions are git tags, `vX.Y.Z`; what each one adds, and how the number is
chosen, is in [`CHANGELOG.md`](CHANGELOG.md).

Third-party code and toolchains (the micro-ROS agent, ESP-IDF, the Pico SDK)
are not vendored: BARC's are listed in
[`docs/en/barc/dependencies.md`](docs/en/barc/dependencies.md) and the bench's in
[`projects/test_bench/dependencies.md`](projects/test_bench/dependencies.md).
