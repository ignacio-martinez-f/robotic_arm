"""Where the repo and the out-of-git external tree are, worked out in one place.

Taught routes, the tool library, the pad's profiles and the extra worlds are
runtime data rather than code, so they live BESIDE the repo instead of inside
it -- the layout projects/barc/scripts/bootstrap.sh creates:

    <umbrella>/robotic_arm/            <- this repo          (repo_root)
    <umbrella>/robotic_arm_external/   <- the external tree  (external_root)
        barc/  arm_control/  test_bench/

Usage::

    from barc_utils.paths import external_path, repo_root, resolve

    library = resolve(param_value, "ARM_ROUTES_DIR", "barc", "routes")
    scripts = os.path.join(repo_root(), "projects", "barc", "scripts")

WHY
  Every caller names files inside the same two trees, so every caller has to
  reach the same answer. Path arithmetic goes wrong silently: a derivation
  that is one directory short still returns a string, nothing raises, and the
  mistake surfaces as an operator told there are no routes on a machine where
  there plainly are. One derivation, anchored on barc's own share directory,
  gives every package the same answer whatever depth it sits at.

WHAT IT OWNS
  repo_root()       the checkout this workspace was built from
  external_root()   the external tree; ARM_EXTERNAL_ROOT overrides it
  external_path()   external_root() joined with the rest of the way
  resolve()         parameter, then environment variable, then external tree:
                    the order every node that reads a library follows

WHAT IT DOES NOT DO
  Check that anything exists. A missing tree comes back as the path the
  operator should create beside their own repo; the caller decides whether a
  missing file is seeded, reported or an error.
"""

import os

from ament_index_python.packages import get_package_share_directory

# How far the repo sits above an INSTALLED share directory. Written out in
# full because this count is the one thing here that is easy to get wrong in
# the head, and wrong by one it still returns a plausible path:
#
#   0 share  <umbrella>/robotic_arm/projects/barc/ros2_ws/install/barc_utils/share/barc_utils
#   1 ..                                                     ros2_ws/install/barc_utils/share
#   2 ..                                                     ros2_ws/install/barc_utils
#   3 ..                                                     ros2_ws/install        <- NOT the workspace
#   4 ..                                                barc/ros2_ws                <- the workspace
#   5 ..                                       projects/barc
#   6 ..                          robotic_arm/projects
#   7 ..           <umbrella>/robotic_arm                                           <- the repo
#
# The umbrella is one more level up. The count is anchored on barc's OWN share
# and nowhere else, so every caller gets the same answer regardless of how
# deep its own package sits. The directory ament names is a real one even
# under --symlink-install (only the files inside it are symlinks into build/),
# so plain lexical ".." walks the tree drawn above and not some other one.
_SHARE_TO_REPO = 7

# The external tree's name beside the repo, as bootstrap.sh creates it.
_EXTERNAL_DIR = "robotic_arm_external"


def repo_root():
    """The repo this workspace was built from, as an absolute path.

    No guard around the lookup: this module was imported out of barc's own
    install, so barc's share/ is there too. If it somehow is not, the
    workspace was never sourced, and saying so loudly beats handing back a
    path nobody can account for.
    """
    share = get_package_share_directory("barc_utils")
    return os.path.abspath(os.path.join(share, *([os.pardir] * _SHARE_TO_REPO)))


def external_root():
    """Root of the external tree, as an absolute path.

    ARM_EXTERNAL_ROOT wins when it is set. A clone that keeps its external tree
    somewhere else -- a shared disk, a second checkout being compared against
    this one -- has no other way to say so, and the derivation can only ever
    describe the single layout bootstrap.sh builds.

    With nothing set, the DERIVED path comes back whether or not it exists:
    when the tree is missing, what the operator needs to be shown is the
    directory to create beside their own repo, not a path out of somebody
    else's home.
    """
    env = os.environ.get("ARM_EXTERNAL_ROOT")
    if env:
        return os.path.abspath(os.path.expanduser(env))
    return os.path.join(os.path.dirname(repo_root()), _EXTERNAL_DIR)


def external_path(*parts):
    """external_root() joined with the rest of the way::

        external_path("barc", "routes")
        external_path("barc", "tools.yaml")
    """
    return os.path.join(external_root(), *parts)


def resolve(param, env_var, *parts):
    """The parameter, then the environment variable, then the external tree.

    The parameter wins when set: it is what a launch file passes. The variable
    sits between the two so a second library can be tried without editing a
    launch file. The external tree comes last because it is where the file an
    operator actually edits lives. The first two are expanded (~) and made
    absolute, so a relative value means the same thing whatever directory the
    node was started from.

        resolve(g("library_path").value, "ARM_ROUTES_DIR", "barc", "routes")
    """
    if param:
        return os.path.abspath(os.path.expanduser(param))
    env = os.environ.get(env_var)
    if env:
        return os.path.abspath(os.path.expanduser(env))
    return external_path(*parts)
