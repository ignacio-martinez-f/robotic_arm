# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The arm in Gazebo, spawned again with the fitted tool; the world is kept.

link_manager runs it when the tool changes with the simulator open and the
tool Gazebo has is not the fitted one (barc_utils.fitted.gazebo_model): the
arm Gazebo spawned carries its tool in its physics, and the only way to give
it another is a new arm. link_manager stops the sim_description of the old
one first; this file then removes the old entity from the world -- its
controller manager and every controller go with it, the old tool's
included -- and spawns the new one with its controllers (sim_arm.py).

THE ARM COMES BACK WHERE IT WAS. The real arm does not move when its tool is
changed, and the simulated one must not either: an arm that came back at its
zeros would have its wrist straight -- singular -- while BARC still takes it
as armed and homed, so the next cartesian jog would find no IK (-31). The
old arm's joints are read from /joint_states before it is removed
(sim_arm.read_joints) and the new one is spawned with them (initial_value of
each joint, arm.ros2_control.xacro). If none can be read the new arm starts at
its zeros, and says so. Nothing in the world is touched: cubes, a table,
whatever the world holds stay where they are.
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

# Longest wait for the old arm to leave the world [s]; past it the launch fails
# rather than spawn a second arm.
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
    """True while a model named `arm` is listed by Gazebo.

    `world` is not used: `gz model --list` takes no world argument and lists
    the models of the running world."""
    out = subprocess.run(["gz", "model", "--list"], capture_output=True, text=True,
                         timeout=10).stdout
    return any(line.strip() in ("- arm", "arm") for line in out.splitlines())


def _respawn(context, *args, **kwargs):
    # OpaqueFunction body: reads the old arm's joints, removes the old arm and
    # returns the spawn actions of the new one.
    world = _world()
    joints = sim_arm.read_joints()
    print("[sim_respawn] " + (f"the new arm starts where the old one was: {joints}"
                              if joints else
                              "no /joint_states from the old arm: the new one starts at its zeros"),
          flush=True)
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
    return sim_arm.arm_actions(joints)


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=_respawn)])
