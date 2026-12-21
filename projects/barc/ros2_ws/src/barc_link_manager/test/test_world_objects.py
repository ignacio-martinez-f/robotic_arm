# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""world_file.read_world: what reset_world puts back, read from a world file."""

import math
import os

import pytest
from ament_index_python.packages import get_package_share_directory

from barc_utils.paths import gz_resource_dirs
from barc_link_manager.world_file import compose, quat_from_rpy, read_world

HEAD = '<?xml version="1.0" ?>\n<!-- a note with -- in it, as the shipped worlds have -->\n'

CUBE = """<?xml version="1.0" ?>
<sdf version="1.6">
  <model name="{name}">
    {extra}
    <link name="link"/>
  </model>
</sdf>
"""


def world(tmp_path, body, name="w.sdf"):
    """Write a world file with `body` inside <world> and return its path."""
    path = tmp_path / "worlds" / name
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(HEAD + f'<sdf version="1.9"><world name="w">{body}</world></sdf>')
    return str(path)


def model(tmp_path, folder, name, extra="", config=True):
    """A model folder under tmp_path/folder/name, as Gazebo's model:// wants."""
    d = tmp_path / folder / name
    d.mkdir(parents=True)
    sdf = "body.sdf" if config else "model.sdf"
    (d / sdf).write_text(CUBE.format(name=name, extra=extra))
    if config:
        (d / "model.config").write_text(
            f'<?xml version="1.0"?><model><name>{name}</name>'
            f'<sdf version="1.6">{sdf}</sdf></model>')
    return str(d)


def by_name(w):
    return {o.name: o for o in w.objects}


def close(a, b):
    return all(math.isclose(x, y, abs_tol=1e-9) for x, y in zip(a, b))


# ----------------------------------------------------------------------
# Models written in the world
# ----------------------------------------------------------------------
def test_models_static_and_arm(tmp_path):
    """Models become objects in file order with their static flag; the arm and
    what is not a model are left out.
    """
    w = read_world(world(tmp_path, """
        <model name="ground_plane"><static>true</static><link name="link"/></model>
        <model name="cube_a"><pose>0.25 -0.15 0.01 0 0 1.5708</pose><link name="link"/></model>
        <model name="mark"><static>1</static><pose>0.3 0.12 0 0 0 0</pose></model>
        <model name="arm"><link name="link"/></model>
        <model name="cube_b"><link name="link"/></model>
        <light name="sun" type="directional"/>
    """))
    assert w.name == "w"
    assert [o.name for o in w.objects] == ["ground_plane", "cube_a", "mark", "cube_b"]
    objs = by_name(w)
    assert objs["ground_plane"].static and objs["mark"].static
    assert not objs["cube_a"].static
    assert objs["cube_a"].pose[0] == (0.25, -0.15, 0.01)
    assert math.isclose(objs["cube_a"].pose[1][2], math.sin(1.5708 / 2), rel_tol=1e-6)
    assert objs["cube_b"].pose == ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))


def test_model_sdf_has_no_pose_and_absolute_uris(tmp_path):
    """The XML that creates a model again has no pose of its own and absolute
    relative uris; a nested model stays inside it.
    """
    w = read_world(world(tmp_path, """
        <model name="table">
          <pose relative_to="spot">1 0 0 0 0 0</pose>
          <link name="top"><visual name="v"><geometry><mesh>
            <uri>../meshes/top.stl</uri></mesh></geometry></visual>
            <visual name="p"><geometry><mesh><uri>package://x/y.stl</uri></mesh></geometry></visual>
          </link>
          <model name="drawer"><pose>0 0 0.1 0 0 0</pose><link name="l"/></model>
        </model>
        <frame name="spot"><pose>0 2 0 0 0 0</pose></frame>
    """))
    [table] = w.objects                           # the nested drawer comes with it
    assert table.pose[0] == (1.0, 2.0, 0.0)
    assert table.sdf.startswith('<sdf version="1.9"><model name="table">')
    assert "relative_to" not in table.sdf         # its own pose is out
    assert '<model name="drawer"><pose>0 0 0.1 0 0 0</pose>' in table.sdf
    assert os.path.join(str(tmp_path), "meshes", "top.stl") in table.sdf
    assert "package://x/y.stl" in table.sdf


# ----------------------------------------------------------------------
# Includes
# ----------------------------------------------------------------------
def test_includes(tmp_path):
    """Includes are found by model://, by relative path and as Fuel uris; name,
    pose and static come from the include or its model file; a missing one is
    reported.
    """
    models = str(tmp_path / "models")
    model(tmp_path, "models", "box_a", extra="<pose>0.1 0.2 0.3 0 0 0</pose>")
    model(tmp_path, "models", "box_b", config=False)
    model(tmp_path, "models", "pillar", extra="<static>true</static>")
    (tmp_path / "worlds").mkdir()
    (tmp_path / "worlds" / "loose.sdf").write_text(CUBE.format(name="loose", extra=""))
    w = read_world(world(tmp_path, """
        <include><uri>model://box_a</uri><name>a1</name><pose>1 0 0 0 0 0</pose></include>
        <include><uri>model://box_a</uri><name>a2</name></include>
        <include><uri>../models/box_b</uri></include>
        <include><uri>model://pillar</uri></include>
        <include><uri>model://box_a</uri><name>a3</name><static>true</static></include>
        <include><uri>loose.sdf</uri></include>
        <include><uri>model://nowhere</uri><name>ghost</name></include>
        <include><uri>https://fuel.gazebosim.org/1.0/o/models/Coke</uri></include>
    """), [models])
    objs = by_name(w)
    assert list(objs) == ["a1", "a2", "box_b", "pillar", "a3", "loose", ""]
    assert objs["a1"].pose[0] == (1.0, 0.0, 0.0)           # the include's pose
    assert objs["a2"].pose[0] == (0.1, 0.2, 0.3)           # the model file's pose
    assert objs["box_b"].pose[0] == (0.0, 0.0, 0.0)        # none at all
    assert objs["a1"].sdf_filename == os.path.join(models, "box_a", "body.sdf")
    assert objs["box_b"].sdf_filename == os.path.join(models, "box_b", "model.sdf")
    assert objs["pillar"].static and objs["a3"].static and not objs["a1"].static
    assert objs["loose"].sdf_filename == str(tmp_path / "worlds" / "loose.sdf")
    assert objs[""].sdf_filename.startswith("https://")    # Fuel, as it is
    assert w.missing == ["model://nowhere"]


# ----------------------------------------------------------------------
# Poses
# ----------------------------------------------------------------------
def test_relative_to_frames_and_models(tmp_path):
    """Poses relative to frames (attached_to) and to other models are composed
    into the world frame.
    """
    w = read_world(world(tmp_path, """
        <frame name="table"><pose>1 0 0.5 0 0 1.5707963267948966</pose></frame>
        <frame name="corner" attached_to="table"><pose>0.2 0 0 0 0 0</pose></frame>
        <model name="cup"><pose relative_to="corner">0 0 0.1 0 0 0</pose></model>
        <model name="saucer"><pose relative_to="cup">0.1 0 0 0 0 0</pose></model>
    """))
    objs = by_name(w)
    # corner is attached to table, so its pose is in table's frame: x 0.2
    # along table's x, which is the world's y.
    assert close(objs["cup"].pose[0], (1.0, 0.2, 0.6))
    assert close(objs["saucer"].pose[0], (1.0, 0.3, 0.6))
    assert close(objs["cup"].pose[1], quat_from_rpy(0, 0, math.pi / 2))


def test_poses_that_cannot_be_placed(tmp_path):
    """A cycle, an inner frame, an unknown frame and a bad pose are reported
    and left out.
    """
    w = read_world(world(tmp_path, """
        <model name="a"><pose relative_to="b">0 0 0 0 0 0</pose></model>
        <model name="b"><pose relative_to="a">0 0 0 0 0 0</pose></model>
        <model name="c"><pose relative_to="table::top">0 0 0 0 0 0</pose></model>
        <model name="d"><pose relative_to="nobody">0 0 0 0 0 0</pose></model>
        <model name="e"><pose>1 2 3</pose></model>
        <model name="ok"><pose>1 2 3 0 0 0</pose></model>
    """))
    assert [o.name for o in w.objects] == ["ok"]           # the rest are left out
    why = dict(w.problems)
    assert "cycle" in why["a"] and "cycle" in why["b"]
    assert why["c"] == "pose relative to table::top: frames inside a model are not followed"
    assert why["d"] == "pose relative to nobody, which is not in the world"
    assert why["e"] == "a pose needs 6 numbers, not 3"


def test_an_unnamed_model_with_a_bad_pose_is_reported(tmp_path):
    """A model with no name and a pose that cannot be placed is a problem
    listed as "unnamed model"; reading goes on.
    """
    w = read_world(world(tmp_path, """
        <model><pose relative_to="nobody">0 0 0 0 0 0</pose></model>
        <model name="ok"><pose>1 2 3 0 0 0</pose></model>
    """))
    assert [o.name for o in w.objects] == ["ok"]
    assert w.problems == [("unnamed model",
                           "pose relative to nobody, which is not in the world")]


def test_degrees_and_quaternions(tmp_path):
    """Poses in degrees and as quaternions are read; quaternions are
    normalised.
    """
    w = read_world(world(tmp_path, """
        <model name="deg"><pose degrees="true">0 0 0 0 0 90</pose></model>
        <model name="quat"><pose rotation_format="quat_xyzw">1 2 3 0 0 2 2</pose></model>
    """))
    objs = by_name(w)
    half = math.sqrt(0.5)
    assert close(objs["deg"].pose[1], (0, 0, half, half))
    assert close(objs["quat"].pose[1], (0, 0, half, half))  # normalised


def test_compose():
    parent = ((1.0, 0.0, 0.0), quat_from_rpy(0, 0, math.pi / 2))
    child = ((1.0, 0.0, 0.0), quat_from_rpy(0, 0, math.pi / 2))
    p, q = compose(parent, child)
    assert close(p, (1.0, 1.0, 0.0))
    assert close(q, quat_from_rpy(0, 0, math.pi))


def test_no_world(tmp_path):
    path = tmp_path / "m.sdf"
    path.write_text(CUBE.format(name="x", extra=""))
    with pytest.raises(ValueError):
        read_world(str(path))


# ----------------------------------------------------------------------
# What ships
# ----------------------------------------------------------------------
def shipped(name):
    return os.path.join(get_package_share_directory("barc_gazebo"), "worlds", name)


def test_the_shipped_cube_world():
    """The shipped cube_stacking world has its three loose cubes where its file
    puts them.
    """
    w = read_world(shipped("cube_stacking.sdf"), gz_resource_dirs())
    loose = [o for o in w.objects if not o.static]
    assert w.name == "cube_stacking"
    assert [o.name for o in loose] == ["cube_red", "cube_green", "cube_blue"]
    assert [o.pose[0] for o in loose] == [(0.25, -0.15, 0.01), (0.30, -0.15, 0.01),
                                          (0.35, -0.15, 0.01)]
    assert not w.missing and not w.problems


def test_the_default_world_has_nothing_loose():
    w = read_world(shipped("arm_world.sdf"), gz_resource_dirs())
    assert all(o.static for o in w.objects)
    assert not w.missing and not w.problems


def test_the_shipped_red_cube_is_found(tmp_path):
    w = read_world(world(tmp_path, """
        <include><uri>model://red_cube</uri><pose>0.5 -0.3 0.05 0 0 0</pose></include>
    """), gz_resource_dirs())
    [cube] = w.objects
    assert cube.name == "red_cube" and not cube.static
    assert cube.sdf_filename.endswith(os.path.join("models", "red_cube", "model.sdf"))
