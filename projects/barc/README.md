# BARC

BARC is the program that drives a 6-degree-of-freedom robotic arm, and its
digital twin. One application layer (modes, motion, routines, tools, operator
input, supervision) serves three ports to the arm: the simulator (Gazebo
Harmonic and MoveIt 2), USB and WiFi. It is built on ROS 2 Jazzy, with the
firmware of the arm's two boards in this folder too.

<!-- image: BARC in the simulator, filled by the image lot -->

## How to start

On Ubuntu 24.04 or a distribution built on it:

```bash
./scripts/install.sh                      # check, install what is missing, build
./scripts/launch_barc.sh --port sim       # the interface, and open the simulator
./scripts/stop.sh                         # bring it all down
```

## Where the manual is

- [../../docs/en/index.md](../../docs/en/index.md): the whole manual, page by
  page.
- [../../docs/en/barc/getting_started.md](../../docs/en/barc/getting_started.md):
  install, first run in the simulator and on the arm, where the data lives.

## What is in this folder

| Folder | What it holds |
|---|---|
| `ros2_ws/` | The ROS 2 workspace: the 21 packages are in `ros2_ws/src/`. |
| `firmware/` | The firmware of the arm's two boards (central and node), its tools and the calibration records. |
| `scripts/` | Install, launch, stop and command scripts. |
| `config/` | Machine and hardware settings (`paths.env`, `link.env`), tool sheets, example routines. |
| `media/` | Images. |
