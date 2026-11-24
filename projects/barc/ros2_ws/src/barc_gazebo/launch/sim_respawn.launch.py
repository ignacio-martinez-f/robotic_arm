"""The arm in Gazebo, spawned again with the fitted tool; the world is kept.

link_manager runs it when the tool changes with the simulator open and the
tool Gazebo has is not the fitted one (barc_utils.fitted.gazebo_model): the
arm Gazebo spawned carries its tool in its physics, and the only way to give
it another is a new arm. Before this, link_manager stops the sim_description
of the old one; this file removes the old entity from the world -- its
controller manager and every controller go with it, the old tool's
included -- and spawns the new one with its controllers (sim_arm.py).

THE ARM COMES BACK AT ITS ZERO POSTURE, home. A tool is changed by hand (or
in a station, later), never with a part in the jaws, so where the arm was is
not kept: the new arm appears in the fixed tool-change posture, and nothing
in the world is touched. Cubes, a table, whatever the world holds stay where
they are.
"""
import os
import re
import subprocess
import sys
import time

from launch import LaunchDescription
from launch.actions import OpaqueFunction

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sim_arm  # noqa: E402  (beside this file)

# How long the old arm is waited for to leave the world [s].
REMOVE_WAIT = 10.0


def _world():
    """The running world's name, from Gazebo's own list of services."""
    out = subprocess.run(["gz", "service", "-l"], capture_output=True, text=True,
                         timeout=10).stdout
    for line in out.splitlines():
        m = re.match(r"^/world/([^/]+)/remove$", line.strip())
        if m:
            return m.group(1)
    raise RuntimeError("no Gazebo world is answering")


def _arm_present(world):
    out = subprocess.run(["gz", "model", "--list"], capture_output=True, text=True,
                         timeout=10).stdout
    return any(line.strip() in ("- arm", "arm") for line in out.splitlines())


def _respawn(context, *args, **kwargs):
    world = _world()
    subprocess.run(["gz", "service", "-s", f"/world/{world}/remove",
                    "--reqtype", "gz.msgs.Entity", "--reptype", "gz.msgs.Boolean",
                    "--timeout", "5000", "--req", 'name: "arm" type: MODEL'],
                   capture_output=True, text=True, timeout=15)
    waited = 0.0
    while _arm_present(world) and waited < REMOVE_WAIT:
        time.sleep(0.5)
        waited += 0.5
    if _arm_present(world):
        raise RuntimeError(f"the old arm is still in world {world} after {REMOVE_WAIT:g} s")
    return sim_arm.arm_actions()


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=_respawn)])
