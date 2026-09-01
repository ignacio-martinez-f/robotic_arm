"""Where the out-of-git external tree is, worked out in one place.

Taught routes, the tool library and the pad's profiles are runtime data rather
than code, so they live BESIDE the repo instead of inside it -- the layout
scripts/bootstrap.sh creates:

    <umbrella>/robotic_arm/            <- this repo
    <umbrella>/robotic_arm_external/   <- what this module points at
        simulator/  arm_control/  test_bench/

Shared rather than copied because four callers wanted the same answer and each
worked it out for itself. Path arithmetic drifts silently, which is the worst
way for a path to be wrong: a derivation that is off by one directory still
returns a string, so nothing raises, the caller quietly takes whatever it was
told to fall back to, and the mistake only ever surfaces as an operator being
told there are no routes on a machine where there plainly are.

It qualifies for sim_common under this package's own rule: it is not
convenience shared between two nodes, it is an answer every node has to reach
IDENTICALLY, because they are all naming files inside the same tree.

Usage::

    from sim_common.rutas import external_path

    library = external_path("simulator", "routes")
"""

import os

from ament_index_python.packages import get_package_share_directory

# How far the umbrella sits above an INSTALLED share directory. Written out in
# full because counting it in the head is precisely how it was got wrong: the
# launch files that used to derive this landed on `.../ros2_ws/install`, called
# it the workspace, and every level after that was one short -- so the derived
# tree never existed, the isdir() test never passed, and the fallback path was
# what actually ran, every single time, on every machine.
#
#   0 share  <umbrella>/robotic_arm/projects/simulator/ros2_ws/install/sim_common/share/sim_common
#   1 ..                                                          ros2_ws/install/sim_common/share
#   2 ..                                                          ros2_ws/install/sim_common
#   3 ..                                                          ros2_ws/install   <- NOT the workspace
#   4 ..                                                simulator/ros2_ws           <- the workspace
#   5 ..                                       projects/simulator
#   6 ..                          robotic_arm/projects
#   7 ..           <umbrella>/robotic_arm                                           <- the repo
#   8 ..           <umbrella>                                                       <- sibling of the tree
#
# The count is anchored on sim_common's OWN share and nowhere else, so every
# caller gets the same answer regardless of how deep its own package sits. The
# directory ament names is a real one even under --symlink-install (only the
# files inside it are symlinks into build/), so plain lexical ".." walks the
# tree drawn above and not some other one.
_SHARE_TO_UMBRELLA = 8


def external_root():
    """Root of the external tree, as an absolute path.

    ARM_EXTERNAL_ROOT wins when it is set. A clone that keeps its external tree
    somewhere else -- a shared disk, a second checkout being compared against
    this one -- has no other way to say so, and the derivation can only ever
    describe the single layout bootstrap.sh builds.

    With nothing set, the DERIVED path comes back whether or not it exists.
    That is deliberate: when the tree is missing, what the operator needs to be
    shown is the directory they should create, beside their own repo. Answering
    instead with a path out of somebody else's home sends them looking in a
    place they have never had.
    """
    env = os.environ.get("ARM_EXTERNAL_ROOT")
    if env:
        return os.path.abspath(os.path.expanduser(env))

    # No guard around the lookup: this module was imported out of sim_common's
    # own install, so sim_common's share/ is there too. If it somehow is not,
    # the workspace was never sourced, and saying so loudly beats handing back
    # a path that nobody can account for.
    share = get_package_share_directory("sim_common")
    umbrella = os.path.abspath(
        os.path.join(share, *([os.pardir] * _SHARE_TO_UMBRELLA)))
    return os.path.join(umbrella, "robotic_arm_external")


def external_path(*parts):
    """external_root() joined with the rest of the way::

        external_path("simulator", "routes")
        external_path("simulator", "tools.yaml")
    """
    return os.path.join(external_root(), *parts)
