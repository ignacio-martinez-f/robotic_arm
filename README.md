# Robotic Arm

Repository for the robotic arm project (Mechanical Engineering thesis).
Monorepo grouping the subprojects of the system.

## Structure

- `projects/`
  - `test_bench/` — single-motor test bench (NEMA digital twin): firmware + ROS2 control.
  - `barc/` — digital twin of the arm (Gazebo + MoveIt2) and its application layer.
  - `arm_control/` — full arm control (future).
- `scripts/` — launch scripts, one folder per project (`barc/`, `test_bench/`, …).
  Each folder is self-contained: it carries its own copy of the tools it needs
  (bootstrap, micro-ROS agent, firmware reset).
- `config/` — external paths and network values, organized per package. The one
  place to configure a clone (see [`config/README.md`](config/README.md)).
- `docs/` — supporting documentation (BOM, PCB, diagrams).

Each subproject declares its own external dependencies in
`projects/<name>/dependencies.md`.

## Getting the tree onto another machine

**The remote is a private GitHub repository:**
`git@github.com:ignacio-martinez-f/robotic_arm.git`. Private means the page
answers 404 to anyone not signed in, and that cloning needs a credential the
repository knows — over ssh, a key registered on the account or a deploy key on
the repository; over https, a personal access token in place of the password.
With that in place, every `git clone <repo-url>` in this documentation is this
one:

```bash
git clone git@github.com:ignacio-martinez-f/robotic_arm.git robotic_arm
```

GitHub only holds what has been pushed. The machine where the work is done is
ahead of `origin/main` between a commit and its push, and until then it is the
only place that work exists; and a new machine may have no key yet. Both cases
have the same answer: git speaks its own protocol over an ordinary ssh login to
the machine that already has the tree, with nothing installed or served there:

```bash
# Clone over ssh, from the machine that has it
git clone ssh://<host>/~/tesis_robotic_arm/robotic_arm robotic_arm

# The scp-like spelling of the same thing, if you prefer it
git clone <host>:tesis_robotic_arm/robotic_arm robotic_arm
```

When the two machines are never up at the same time — a USB stick, an
attachment — a **bundle** carries the whole repository, every branch and every
commit, in a single file:

```bash
# on the machine that has the repo (read-only: it changes nothing there)
git bundle create /tmp/robotic_arm.bundle --all      # 3.8 MB

# on the new machine, once the file is across
git clone /tmp/robotic_arm.bundle robotic_arm
cd robotic_arm
git remote remove origin    # it points at the bundle file, which is not a repo
                            # you can pull from tomorrow
```

### Do not copy the working tree

Both commands above rebuild the tree out of what is *versioned*, and that is
most of the point. What is versioned is a few megabytes across some three
hundred files; the directory holding it measures two gigabytes. Three commands
say so on whatever the tree looks like the day you read this:

    git ls-files | wc -l                          # files under version control
    git ls-files -z | xargs -0 du -cb | tail -1   # what they weigh, in bytes
    du -sh .                                      # what the directory weighs

The middle figure is deliberately not transcribed here: every commit moves it,
this paragraph included, so a pasted total would be wrong by the time anyone
read it. The gap between the second and the third is what matters and does not
move — build output and one editor's source index, none of it versioned. The
clone from the bundle above came out at 11 MB, history included.

Size is not the reason to avoid `rsync`, though. The reason is
`projects/barc/ros2_ws/install/`. `colcon build --symlink-install` fills it
with symlinks whose targets are **absolute paths on the machine that built it**:

    $ find projects/barc/ros2_ws/install -type l | wc -l
    833
    $ find projects/barc/ros2_ws/install -type l -lname '/home/*' | wc -l
    821

Copying carries the links across unchanged: after a `cp -a` of that directory,
821 of the 833 still aim at the tree they came from, a path that on the new
machine belongs to nobody. Among them is the entry that makes each package
visible to ROS at all:

    install/sim_gazebo/share/ament_index/resource_index/packages/sim_gazebo
        -> /home/<the-other-user>/.../build/sim_gazebo/ament_cmake_index/...

And nothing catches it, because the one file that gets checked is a real file
and survives the copy intact. `scripts/barc/launch_barc.sh` guards on
exactly this and nothing else:

    if [ ! -f "$WS/install/setup.bash" ]; then

So the guard passes, a broken overlay is sourced, `ros2 launch sim_gazebo ...`
finds no such package, `move_action` never appears, and two minutes later the
launcher gives up with

    Gazebo/MoveIt did not come up in 2 minutes. The log:

which reads like a slow machine and is a copied `install/`. If the tree did
arrive by `rsync` or `cp`, then before anything else on the new machine, throw
the build output away and let it be built there:

```bash
rm -rf projects/barc/ros2_ws/{build,install,log}
```

The three are in `.gitignore`, so a clone never has them. That is the whole
reason cloning is the supported route.

## Where to start

With the tree in place, the simulator has one document that goes from a bare
Ubuntu 24.04 to a moving arm in the order things have to happen:
[`projects/barc/dependencies.md`](projects/barc/dependencies.md),
section **"From nothing to a moving arm"**. Follow that one, top to bottom. The
order of the steps is written there and summarised nowhere, this page included.

[`projects/barc/README.md`](projects/barc/README.md) is what the
simulator *is* — its packages and what each of them does — and
[`projects/barc/ARCHITECTURE.md`](projects/barc/ARCHITECTURE.md) is how
they fit together. For the bench,
[`projects/test_bench/dependencies.md`](projects/test_bench/dependencies.md).

## External dependencies

Third-party code and toolchains (the micro-ROS agent, ESP-IDF, Pico SDK) are not
vendored. Each subproject lists what it needs and how to obtain it in its own
`dependencies.md` — e.g. `projects/test_bench/dependencies.md`.

## Using a single subproject

You do not need the whole repo to work on one subproject. Each one is
self-contained — its code under `projects/`, its scripts under `scripts/` and
its configuration under `config/`, with its own copy of anything the other one
also uses — so a sparse checkout takes just those three folders:

```bash
git clone --sparse git@github.com:ignacio-martinez-f/robotic_arm.git robotic_arm
cd robotic_arm

# the bench
git sparse-checkout set projects/test_bench scripts/test_bench config/test_bench

# BARC (the arm program; Gazebo is one of its ports)
git sparse-checkout set projects/barc scripts/barc config/barc
```

Nothing is shared between the two: `arm_description` lives inside
`projects/barc/ros2_ws/src/arm_description`, and the micro-ROS agent tools and
`bootstrap.sh` exist once per project. Add `docs` to either line if you want
the hardware documentation as well.

Sparse-checkout instructions usually pair `--sparse` with `--filter=blob:none`.
GitHub honours it. The plain ssh login of the fallback route does not: that
needs `uploadpack.allowFilter` on the serving side, and without it the answer is

    warning: filtering not recognized by server, ignoring

printed twice, and the clone quietly becomes a complete one. No harm done either
way — the whole history is a few megabytes — which is why it is left out above
instead of being explained every time.

From there on it is the same as a full checkout: that subproject's
`dependencies.md`, from the top.
