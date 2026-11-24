"""stack_sim.loose_objects: what reset_world puts back, read from a world file."""

import math
import os

from ament_index_python.packages import get_package_share_directory

from barc_link_manager.stack_sim import loose_objects

WORLD = """<?xml version="1.0" ?>
<!-- a note with -- in it, as the shipped worlds have -->
<sdf version="1.6">
  <world name="w">
    <model name="ground_plane"><static>true</static><link name="link"/></model>
    <model name="cube_a"><pose>0.25 -0.15 0.01 0 0 1.5708</pose><link name="link"/></model>
    <include><uri>../props/red_cube.sdf</uri><name>prop</name><pose>0.5 0 0.05 0 0 0</pose></include>
    <model name="mark"><static>1</static><pose>0.3 0.12 0 0 0 0</pose></model>
    <model name="cube_b"><link name="link"/></model>
  </world>
</sdf>
"""


def test_loose_objects(tmp_path):
    path = tmp_path / "w.sdf"
    path.write_text(WORLD)
    world, objects = loose_objects(str(path))
    assert world == "w"
    names = [n for n, _p, _q in objects]
    assert names == ["cube_a", "prop", "cube_b"]       # static ones are not loose
    _n, pos, quat = objects[0]
    assert pos == (0.25, -0.15, 0.01)
    assert math.isclose(quat[2], math.sin(1.5708 / 2), rel_tol=1e-6)
    assert objects[2][1] == (0.0, 0.0, 0.0)            # no pose: the origin


def test_the_shipped_cube_world():
    path = os.path.join(get_package_share_directory("barc_gazebo"), "worlds",
                        "cube_stacking.sdf")
    world, objects = loose_objects(path)
    assert world == "cube_stacking"
    assert [n for n, _p, _q in objects] == ["cube_red", "cube_green", "cube_blue"]
    assert [p for _n, p, _q in objects] == [(0.25, -0.15, 0.01), (0.30, -0.15, 0.01),
                                            (0.35, -0.15, 0.01)]
