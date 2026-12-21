> Spanish version: [../es/repository.md](../es/repository.md)
> Both files have the same structure; change them together.

# The repository

How the tree gets onto a machine, why it is cloned and never copied, and how to
take one project alone. The index of the whole manual is [`index.md`](index.md).

## Getting the tree onto another machine

The remote is a public GitHub repository:
<https://github.com/ignacio-martinez-f/robotic_arm>. Anyone can clone it over
https, with no account; pushing needs write access: over ssh, a key registered
on the account or a deploy key on the repository; over https, a personal access
token in place of the password. Every `git clone <repo-url>` in this manual is
this one:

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

# The scp-like spelling of the same thing
git clone <host>:<path-to>/robotic_arm robotic_arm
```

When the two machines are never up at the same time (a USB stick, an
attachment), a bundle carries the whole repository, every branch and every
commit, in a single file:

```bash
# on the machine that has the repo (read-only: it changes nothing there)
git bundle create /tmp/robotic_arm.bundle --all

# on the new machine, once the file is across
git clone /tmp/robotic_arm.bundle robotic_arm
cd robotic_arm
git remote remove origin    # it points at the bundle file, which is not a
                            # repository to pull from later
```

## Do not copy the working tree

The commands above rebuild the tree out of what is versioned. What is versioned
is a few megabytes; the directory that holds it, once built, measures gigabytes.
Three commands say so on whatever the tree looks like today:

    git ls-files | wc -l                          # files under version control
    git ls-files -z | xargs -0 du -cb | tail -1   # what they weigh, in bytes
    du -sh .                                      # what the directory weighs

The gap between the second and the third is build output and editor indexes,
none of it versioned.

Size is not the reason to avoid `rsync` or `cp`, though. The reason is
`projects/barc/ros2_ws/install/`. `colcon build --symlink-install` fills it
with symlinks whose targets are absolute paths on the machine that built it:

    find projects/barc/ros2_ws/install -type l | wc -l
    find projects/barc/ros2_ws/install -type l -lname '/home/*' | wc -l

A copy carries the links across unchanged: on the new machine they aim at a
path that belongs to nobody. Among them is the entry that makes each package
visible to ROS at all:

    install/barc_gazebo/share/ament_index/resource_index/packages/barc_gazebo
        -> /home/<the-other-user>/.../build/barc_gazebo/ament_cmake_index/...

Nothing catches it, because the one file the scripts check is a real file and
survives the copy. `projects/barc/scripts/launch_barc.sh` guards on this and
nothing else:

    if [ ! -f "$WS/install/setup.bash" ]; then

So the guard passes, a broken overlay is sourced, and the launcher starts. The
failure shows up when the simulator port opens: `ros2 launch barc_gazebo ...`
finds no such package, `move_action` never appears, `sim_stack.sh` gives up
with

    Gazebo/MoveIt did not come up in 2 minutes. The log:

and `link_manager` goes to FAILED and names `/tmp/arm_link_manager.log`. That
reads like a slow machine and is a copied `install/`. If the tree did arrive by
`rsync` or `cp`, then before anything else on the new machine, throw the build
output away and let it be built there:

```bash
rm -rf projects/barc/ros2_ws/{build,install,log}
```

The three are in `.gitignore`, so a clone never has them.

## Taking one project alone

Each project keeps its code, scripts and configuration in its own folder under
`projects/`, so a sparse checkout takes just that folder. The manual of every
project is in `docs/`: add it to the same line.

```bash
git clone --sparse https://github.com/ignacio-martinez-f/robotic_arm.git robotic_arm
cd robotic_arm

# BARC (the arm's program; the simulator is one of its ports)
git sparse-checkout set projects/barc docs

# the test bench
git sparse-checkout set projects/test_bench docs

# the MATLAB sizing study
git sparse-checkout set projects/matlab_sizing docs
```

BARC and the test bench share nothing: `barc_description` lives inside
`projects/barc/ros2_ws/src/barc_description`, and the micro-ROS agent tools and
`bootstrap.sh` exist once per project. The probe tower is the exception: its
package is built on top of BARC's workspace, so it needs `projects/barc` too
(see [`probe_tower.md`](probe_tower.md)).

Sparse-checkout instructions usually pair `--sparse` with `--filter=blob:none`.
GitHub honours it. A plain ssh login to another machine does not: that needs
`uploadpack.allowFilter` on the serving side, and without it the answer is

    warning: filtering not recognized by server, ignoring

and the clone becomes a complete one. The whole history is a few megabytes, so
the filter is left out above.

From there on it is the same as a full checkout: BARC's
[`barc/getting_started.md`](barc/getting_started.md), the bench's
[`test_bench/index.md`](test_bench/index.md), the study's
[`matlab_sizing.md`](matlab_sizing.md).
