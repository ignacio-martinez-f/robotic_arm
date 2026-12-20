# Robotic Arm

Repository for the robotic arm project.
Monorepo grouping the subprojects of the system.

![BARC running a routine in the simulator](projects/barc/media/barc_gui.png)

## Structure

One folder per project; each one holds everything it needs — its ROS 2
workspace, its scripts and its configuration — and can be checked out alone.

```
projects/
  barc/            BARC, the program that drives the arm
    ros2_ws/src/     its 21 ROS 2 packages (barc_*, plus arm_interfaces)
    scripts/         install, launch, stop, the terminal CLI
    config/          machine and link settings, the example routine
    README.md        what BARC is and how its parts fit
    dependencies.md  installing it by hand, step by step
  probe_tower/     the probe tower for the arm's calibration (outside BARC:
                   it meets BARC through topics and the data folder)
    firmware/        its board's sketch (Arduino Uno or ESP32-S3)
    ros2_ws/src/     the probe_tower package, built on top of BARC's
    barc_data/       its world, model and routine for BARC's data folder
  test_bench/      the single-motor test bench (NEMA digital twin)
    firmware/        ESP32-P4 motor controller, RP2040 sensor node
    ros2_ws/src/     nema_bench packages
    scripts/  config/
docs/              the arm's design: transmissions, MATLAB sizing study
```

BARC's own data — taught routines, tools, pad profiles — is not in the repo: it
lives in `~/.local/share/barc/` on each machine.

**To install BARC:** `./projects/barc/scripts/install.sh`. What comes after
1.0 is in [`projects/barc/ROADMAP.md`](projects/barc/ROADMAP.md).

## Getting the tree onto another machine

**The remote is a public GitHub repository:**
<https://github.com/ignacio-martinez-f/robotic_arm>. Anyone can clone it over
https, with no account; pushing needs write access — over ssh, a key registered
on the account or a deploy key on the repository; over https, a personal access
token in place of the password. Every `git clone <repo-url>` in this
documentation is this one:

```bash
git clone https://github.com/ignacio-martinez-f/robotic_arm.git robotic_arm
```

GitHub only holds what has been pushed. The machine where the work is done is
ahead of `origin/main` between a commit and its push, and until then it is the
only place that work exists; and a new machine may have no key yet. Both cases
have the same answer: git speaks its own protocol over an ordinary ssh login to
the machine that already has the tree, with nothing installed or served there:

```bash
# Clone over ssh, from the machine that has it
git clone ssh://<host>/~/<path-to>/robotic_arm robotic_arm

# The scp-like spelling of the same thing, if you prefer it
git clone <host>:<path-to>/robotic_arm robotic_arm
```

When the two machines are never up at the same time — a USB stick, an
attachment — a **bundle** carries the whole repository, every branch and every
commit, in a single file:

```bash
# on the machine that has the repo (read-only: it changes nothing there)
git bundle create /tmp/robotic_arm.bundle --all

# on the new machine, once the file is across
git clone /tmp/robotic_arm.bundle robotic_arm
cd robotic_arm
git remote remove origin    # it points at the bundle file, which is not a repo
                            # you can pull from tomorrow
```

### Do not copy the working tree

Both commands above rebuild the tree out of what is *versioned*, and that is
most of the point. What is versioned is a few megabytes across a few hundred
files; the directory holding it measures two gigabytes. Three commands
say so on whatever the tree looks like the day you read this:

    git ls-files | wc -l                          # files under version control
    git ls-files -z | xargs -0 du -cb | tail -1   # what they weigh, in bytes
    du -sh .                                      # what the directory weighs

The middle figure is deliberately not transcribed here: every commit moves it,
this paragraph included, so a pasted total would be wrong by the time anyone
read it. The gap between the second and the third is what matters and does not
move — build output and one editor's source index, none of it versioned. A
clone from the bundle above is a few megabytes, history included.

Size is not the reason to avoid `rsync`, though. The reason is
`projects/barc/ros2_ws/install/`. `colcon build --symlink-install` fills it
with symlinks whose targets are **absolute paths on the machine that built it**:

    $ find projects/barc/ros2_ws/install -type l | wc -l
    $ find projects/barc/ros2_ws/install -type l -lname '/home/*' | wc -l

Copying carries the links across unchanged: after a `cp -a` of that directory,
all but a handful still aim at the tree they came from, a path that on the new
machine belongs to nobody. Among them is the entry that makes each package
visible to ROS at all:

    install/barc_gazebo/share/ament_index/resource_index/packages/barc_gazebo
        -> /home/<the-other-user>/.../build/barc_gazebo/ament_cmake_index/...

And nothing catches it, because the one file that gets checked is a real file
and survives the copy intact. `projects/barc/scripts/launch_barc.sh` guards on
exactly this and nothing else:

    if [ ! -f "$WS/install/setup.bash" ]; then

So the guard passes, a broken overlay is sourced, and the launcher starts. The
failure shows up when the simulator port opens: `ros2 launch barc_gazebo ...`
finds no such package, `move_action` never appears, `sim_stack.sh` gives up
after two minutes with

    Gazebo/MoveIt did not come up in 2 minutes. The log:

and `link_manager` goes to FAILED and names `/tmp/arm_link_manager.log`. That
reads like a slow machine and is a copied `install/`. If the tree did
arrive by `rsync` or `cp`, then before anything else on the new machine, throw
the build output away and let it be built there:

```bash
rm -rf projects/barc/ros2_ws/{build,install,log}
```

The three are in `.gitignore`, so a clone never has them. That is the whole
reason cloning is the supported routine.

## License and versions

Copyright 2026 Ignacio Martínez & Sebastián Weith. The arm's mechanical
design and 3D models are by Sebastián Weith; the software, firmware and
electronics by Ignacio Martínez.

Free to use, study and modify for any **noncommercial** purpose, always
crediting the authors. Commercial use needs a separate license from both.

- **Software** — source code, scripts, configuration, robot descriptions,
  firmware and the MATLAB code — under the
  [PolyForm Noncommercial License 1.0.0](LICENSE).
- **Documentation and 3D models** — the documents of `docs/` and the `*.stl`
  meshes — under [CC BY-NC-SA 4.0](LICENSES/CC-BY-NC-SA-4.0.txt).

Up to 2026-12-18 the repository was under Apache-2.0 and CC BY 4.0.
[`NOTICE`](NOTICE) says exactly what falls under each license, what they do
not cover, the exception for the commercial motors' geometry inside the
meshes, and the third-party code.

BARC's versions are git tags, `vX.Y.Z`; what each one adds, and how the
number is chosen, is in [`CHANGELOG.md`](CHANGELOG.md).

## Where to start

With the tree in place, `./projects/barc/scripts/install.sh` installs BARC on the
machine: it checks what is missing, asks once and does it. Behind it is one
document that goes from a bare Ubuntu 24.04 to a moving arm in the order
things have to happen:
[`projects/barc/dependencies.md`](projects/barc/dependencies.md).
Follow that one, top to bottom. The order of the steps is written there and
summarised nowhere, this page included.

[`projects/barc/README.md`](projects/barc/README.md) is what
BARC *is* — its packages and what each of them does — and
[`projects/barc/ARCHITECTURE.md`](projects/barc/ARCHITECTURE.md) is how
they fit together. For the bench,
[`projects/test_bench/dependencies.md`](projects/test_bench/dependencies.md).

## External dependencies

Third-party code and toolchains (the micro-ROS agent, ESP-IDF, Pico SDK) are not
vendored. Each subproject lists what it needs and how to obtain it in its own
`dependencies.md` — `projects/barc/dependencies.md`,
`projects/test_bench/dependencies.md`.

## Using a single subproject

You do not need the whole repo to work on one subproject. Each one is
self-contained — its code, scripts and configuration in its own folder under
`projects/`, with its own copy of anything the other one also uses — so a
sparse checkout takes just that folder:

```bash
git clone --sparse git@github.com:ignacio-martinez-f/robotic_arm.git robotic_arm
cd robotic_arm

# the bench
git sparse-checkout set projects/test_bench

# BARC (the arm program; Gazebo is one of its ports)
git sparse-checkout set projects/barc
```

Nothing is shared between the two: `barc_description` lives inside
`projects/barc/ros2_ws/src/barc_description`, and the micro-ROS agent tools and
`bootstrap.sh` exist once per project. Add `docs` to either line if you want
the hardware documentation as well.

Sparse-checkout instructions usually pair `--sparse` with `--filter=blob:none`.
GitHub honours it. The plain ssh login of the fallback routine does not: that
needs `uploadpack.allowFilter` on the serving side, and without it the answer is

    warning: filtering not recognized by server, ignoring

printed twice, and the clone quietly becomes a complete one. No harm done either
way — the whole history is a few megabytes — which is why it is left out above
instead of being explained every time.

From there on it is the same as a full checkout: that subproject's
`dependencies.md`, from the top.
