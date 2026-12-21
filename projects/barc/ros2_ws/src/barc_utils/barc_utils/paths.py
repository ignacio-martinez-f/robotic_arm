# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Where the repo and BARC's data folder are, worked out in one place.

Taught routines, the tool library, the pad's profiles and the extra worlds are
the operator's data rather than code, so they live outside the repo, in the
data folder every Linux program of the desktop uses for its own:

    ~/.local/share/barc/            <- the data folder      (data_root)
        routines/  tools/  controller_profiles.yaml  worlds/  models/  fitted_tool.*

($XDG_DATA_HOME/barc when the session sets XDG_DATA_HOME; $BARC_DATA_DIR
overrides both.) It does not depend on where the repo was cloned, so a second
clone, a moved clone or a fresh install all find the same library.

Usage::

    from barc_utils.paths import data_path, repo_root, resolve

    library = resolve(param_value, "BARC_ROUTINES_DIR", "routines")
    scripts = os.path.join(repo_root(), "projects", "barc", "scripts")

WHY
  Every caller names files inside the same two trees, so every caller has to
  reach the same answer. Path arithmetic goes wrong silently: a derivation
  that is one directory short still returns a string, nothing raises, and the
  mistake surfaces as an operator told there are no routines on a machine where
  there plainly are. One function per tree gives every package the same
  answer.

WHAT IT OWNS
  repo_root()       the checkout this workspace was built from
  data_root()       the data folder; BARC_DATA_DIR overrides it
  data_path()       data_root() joined with the rest of the way
  gz_resource_dirs()  Gazebo's resource path: where model:// and bare world
                    names are found
  resolve()         parameter, then environment variable, then data folder:
                    the order every node that reads a library follows

WHAT IT DOES NOT DO
  Check that anything exists. A missing folder comes back as the path to
  create; the caller decides whether a missing file is seeded, reported or an
  error.
"""

import os

from ament_index_python.packages import get_package_share_directory

# How far the repo sits above an INSTALLED share directory [directory levels].
# Written out in
# full because this count is easy to get wrong in the head, and wrong by one
# it still returns a plausible path:
#
#   0 share  <...>/robotic_arm/projects/barc/ros2_ws/install/barc_utils/share/barc_utils
#   1 ..                                           ros2_ws/install/barc_utils/share
#   2 ..                                           ros2_ws/install/barc_utils
#   3 ..                                           ros2_ws/install        <- NOT the workspace
#   4 ..                                      barc/ros2_ws                <- the workspace
#   5 ..                             projects/barc
#   6 ..                robotic_arm/projects
#   7 ..       <...>/robotic_arm                                          <- the repo
#
# The count is anchored on barc_utils' OWN share and nowhere else, so every
# caller gets the same answer regardless of how deep its own package sits. The
# directory ament names is a real one even under --symlink-install (only the
# files inside it are symlinks into build/), so plain lexical ".." walks the
# tree drawn above and not some other one.
_SHARE_TO_REPO = 7


def repo_root():
    """The repo this workspace was built from, as an absolute path.

    No guard around the lookup: this module was imported out of barc_utils'
    own install, so its share/ is there too. If it somehow is not, the
    workspace was never sourced, and saying so loudly beats handing back a
    path nobody can account for.
    """
    share = get_package_share_directory("barc_utils")
    return os.path.abspath(os.path.join(share, *([os.pardir] * _SHARE_TO_REPO)))


def data_root():
    """BARC's data folder, as an absolute path.

    BARC_DATA_DIR wins when it is set: a library kept on another disk, or a
    second one tried without touching the first. Otherwise the XDG data
    folder: $XDG_DATA_HOME/barc, or ~/.local/share/barc when the session does
    not set it (most do not), as the XDG specification says.

    The path comes back whether or not it exists.
    """
    env = os.environ.get("BARC_DATA_DIR")
    if env:
        return os.path.abspath(os.path.expanduser(env))
    base = os.environ.get("XDG_DATA_HOME") or os.path.join("~", ".local", "share")
    return os.path.abspath(os.path.join(os.path.expanduser(base), "barc"))


def data_path(*parts):
    """data_root() joined with the rest of the way::

        data_path("routines")
        data_path("controller_profiles.yaml")
    """
    return os.path.join(data_root(), *parts)


def resolve(param, env_var, *parts):
    """The parameter, then the environment variable, then the data folder.

    The parameter wins when set: it is what a launch file passes. The variable
    sits between the two so a second library can be tried without editing a
    launch file. The data folder comes last because it is where the file an
    operator actually edits lives. The first two are expanded (~) and made
    absolute, so a relative value means the same thing whatever directory the
    node was started from.

        resolve(g("library_path").value, "BARC_ROUTINES_DIR", "routines")
    """
    if param:
        return os.path.abspath(os.path.expanduser(param))
    env = os.environ.get(env_var)
    if env:
        return os.path.abspath(os.path.expanduser(env))
    return data_path(*parts)


def gz_resource_dirs():
    """The folders Gazebo looks in, in order: GZ_SIM_RESOURCE_PATH's entries.

    gazebo.launch.py sets the variable from this list, and link_manager
    finds a world's includes with it (world_file), so both resolve
    model://NAME and a bare world name to the same file:

      the parent of barc_description's share   the arm's meshes (package://)
      barc_gazebo/models, then data models/    objects worlds include
      barc_gazebo/worlds, then data worlds/    bare world names
      whatever GZ_SIM_RESOURCE_PATH already had

    The package's before the operator's: the shipped example answers to its
    name even if a copy of it sits in the data folder. A package not
    installed is left out rather than failing the lookup.
    """
    from ament_index_python.packages import PackageNotFoundError

    def share(pkg, *rest):
        try:
            return [os.path.join(get_package_share_directory(pkg), *rest)]
        except PackageNotFoundError:
            return []

    dirs = [os.path.dirname(d) for d in share("barc_description")]
    dirs += share("barc_gazebo", "models") + [data_path("models")]
    dirs += share("barc_gazebo", "worlds") + [data_path("worlds")]
    dirs += [d for d in os.environ.get("GZ_SIM_RESOURCE_PATH", "").split(os.pathsep) if d]
    return dirs
