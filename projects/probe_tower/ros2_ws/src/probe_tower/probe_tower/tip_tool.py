# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The gripper holding the probe tower's tip, as a tool of its own.

The tip (probe_tip.stl, from the tower's generator) is a block the jaws
grip and a cone ending in a 3 mm ball; tip_mm is from the block's centre,
where the jaws hold it, to the end of the ball. The tool made here is the
gripper's sheet with its TCP moved to that end, so `tcp` is the point that
touches the tower's discs, and its model the gripper's URDF plus the tip.

Made from the library's own gripper (its calibration and model are taken
from there), and made again when tip_mm is measured on the real tip:

    ros2 run probe_tower make_tip_tool --tip-mm 31.8

writes, in the tool library (~/.local/share/barc/tools, or --library):
  ar4_gripper_tip.yaml                   the sheet
  ar4_gripper_tip/ar4_gripper_tip.urdf   the model; its meshes are the gripper's
                                         (../ar4_gripper/meshes) and the tip's
  ar4_gripper_tip/meshes/probe_tip.stl
A file already there is kept as <file>.<date>.bak first.
"""
import argparse
import datetime
import os
import re
import shutil
import sys
import xml.etree.ElementTree as ET

import yaml

# [mm] Block centre to the ball's end. Measured on the arm 2026-12-14: flange
# face to the ball's end 88.0, minus the gripper's TCP 56.2 (the block pushed
# against the bar at the bottom of the jaws; REAL_MEASUREMENTS.md, section 6).
TIP_LEN_MM = 31.8
TIP_MASS_KG = 0.004      # PETG, about 3.2 cm3 at 40 % infill and 4 walls
DEFAULT_LIBRARY = os.path.join(os.path.expanduser("~"), ".local", "share", "barc", "tools")


def tip_mesh():
    """probe_tip.stl as installed (share/probe_tower/meshes), else in the source tree."""
    here = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "meshes", "probe_tip.stl")
    try:
        from ament_index_python.packages import get_package_share_directory
        p = os.path.join(get_package_share_directory("probe_tower"), "meshes", "probe_tip.stl")
        if os.path.isfile(p):
            return p
    except Exception:   # not installed, or no ament: the source tree
        pass
    return os.path.normpath(here)


def _backup(path):
    """Copy `path`, if it exists, to <path>.<date>.bak (numbered when taken)."""
    if os.path.exists(path):
        stamp = datetime.date.today().strftime("%Y%m%d")
        bak, n = f"{path}.{stamp}.bak", 1
        while os.path.exists(bak):
            n += 1
            bak = f"{path}.{stamp}_{n}.bak"
        shutil.copy2(path, bak)


def tip_urdf(gripper_urdf_text, gripper_dir, root, tcp_m, tip_mesh_name, name):
    """The gripper's URDF with its meshes pointing at its own folder and the tip
    fixed to the root at the gripper's TCP, pointing along +x."""
    robot = ET.fromstring(gripper_urdf_text)
    for mesh in robot.iter("mesh"):
        fn = mesh.get("filename") or ""
        if fn.startswith(("package://", "file://")) or os.path.isabs(fn):
            continue
        mesh.set("filename", f"../{gripper_dir}/{fn}")
    robot.set("name", name)
    link = ET.SubElement(robot, "link", name=f"{name}_probe_tip")
    inertial = ET.SubElement(link, "inertial")
    ET.SubElement(inertial, "origin", xyz="0.008 0 0", rpy="0 0 0")
    ET.SubElement(inertial, "mass", value=f"{TIP_MASS_KG}")
    ET.SubElement(inertial, "inertia", ixx="1e-07", ixy="0", ixz="0", iyy="6e-07", iyz="0",
                  izz="6e-07")
    visual = ET.SubElement(link, "visual")
    ET.SubElement(visual, "origin", xyz="0 0 0", rpy="0 0 0")
    geom = ET.SubElement(visual, "geometry")
    ET.SubElement(geom, "mesh", filename=f"meshes/{tip_mesh_name}", scale="0.001 0.001 0.001")
    mat = ET.SubElement(visual, "material", name=f"{name}_probe_tip")
    ET.SubElement(mat, "color", rgba="0.95 0.55 0.2 1")
    joint = ET.SubElement(robot, "joint", name=f"{name}_probe_tip_joint", type="fixed")
    ET.SubElement(joint, "parent", link=root)
    ET.SubElement(joint, "child", link=f"{name}_probe_tip")
    ET.SubElement(joint, "origin", xyz=" ".join(f"{v:.5f}" for v in tcp_m), rpy="0 0 0")
    ET.indent(robot, space="  ")
    head = (f'<?xml version="1.0"?>\n'
            f"<!-- {name}: the gripper's model with the probe tower's tip in its jaws.\n"
            f"     Made by probe_tower's make_tip_tool from {gripper_dir}/: run it again\n"
            f"     rather than editing. The tip's block is centred on the gripper's\n"
            f"     TCP (the jaws' centre), its point along +x. -->\n")
    return head + ET.tostring(robot, encoding="unicode") + "\n"


def tip_sheet(text, gripper, name, tip_mm, urdf_rel):
    """The gripper's sheet with the TCP at the tip's end. Comments are kept.

    The sheet is edited line by line with regular expressions, not loaded and
    dumped as YAML: a dump would drop the gripper sheet's comments.
    """
    sheet = yaml.safe_load(text)
    mount = sheet["mount"]
    if any(abs(a) > 1e-9 for a in mount.get("rpy_deg", [0, 0, 0])):
        raise ValueError(f"{gripper}: rpy_deg is not 0, 0, 0; the tip assumes the jaws "
                         "face +x of the flange")
    tx, ty, tz = mount["tcp_mm"]
    tcp = [round(tx + tip_mm, 2), ty, tz]
    mass = round(float(mount.get("mass_kg", 0.0)) + TIP_MASS_KG, 4)
    lines = text.splitlines()
    if lines and lines[0].startswith("#"):
        lines = lines[1:]
    out = [f"# {name} -- {gripper} holding the probe tower's tip (probe_tower).",
           f"# Made by `ros2 run probe_tower make_tip_tool --tip-mm {tip_mm}` from",
           f"# {gripper}.yaml: run it again (with the tip measured) rather than editing.",
           f"# TCP: the end of the tip's ball, {tip_mm} mm past the jaws' centre.",
           "# The rest is the gripper's sheet as it was:", "#"]
    subs = [
        (r"^(\s*tcp_mm:\s*)\[[^\]]*\].*$",
         lambda m: f"{m.group(1)}[{tcp[0]}, {tcp[1]}, {tcp[2]}]"
                   f"          # the tip's end: {tx} + {tip_mm} (the tip, block centre to ball end)"),
        (r"^(\s*mass_kg:\s*)[0-9.]+.*$",
         lambda m: f"{m.group(1)}{mass}                    # the gripper + the tip ({TIP_MASS_KG} kg)"),
        (r"^(\s*urdf:\s*)\S+.*$", lambda m: f"{m.group(1)}{urdf_rel}"),
        (r"^(\s*description:\s*)[^\n]*$", None),     # only the first one (info's)
        (r"^(\s*)initial:\s*\S+.*$",
         lambda m: f"{m.group(1)}# no `initial`: opening on fitting would drop the tip"),
        (r"^(\s*arg:\s*\{.*default:\s*)[0-9.]+(\s*\}).*$",
         lambda m: f"{m.group(1)}10{m.group(2)}   # the tip's block is 10 mm"),
    ]
    done = set()
    for line in lines:
        new = line
        for i, (pat, rep) in enumerate(subs):
            m = re.match(pat, line)
            if not m or i in done:
                continue
            if rep is None:
                new = f"{m.group(1)}Pinza AR4 con la punta del palpador"
            else:
                new = rep(m)
            done.add(i)
            break
        out.append(new)
    result = "\n".join(out) + "\n"
    check = yaml.safe_load(result)
    if check["mount"]["tcp_mm"] != tcp or check["model"]["urdf"] != urdf_rel:
        raise ValueError(f"{gripper}.yaml: could not move its TCP or model")
    return result


def make(library, gripper="ar4_gripper", name="ar4_gripper_tip", tip_mm=TIP_LEN_MM,
         mesh=None):
    """Write the tool in the library. -> the paths written."""
    mesh = mesh or tip_mesh()
    if not os.path.isfile(mesh):
        raise FileNotFoundError(f"the tip's mesh is not there: {mesh}")
    if not 10.0 <= tip_mm <= 80.0:
        raise ValueError(f"tip_mm {tip_mm}: the tip is about 32 mm")
    sheet_path = os.path.join(library, f"{gripper}.yaml")
    with open(sheet_path, encoding="utf-8") as f:
        text = f.read()
    sheet = yaml.safe_load(text)
    model = (sheet.get("model") or {}).get("urdf")
    if not model:
        raise ValueError(f"{gripper}.yaml has no model.urdf")
    gripper_urdf = os.path.join(library, model)
    gripper_dir = os.path.dirname(model)
    with open(gripper_urdf, encoding="utf-8") as f:
        urdf_text = f.read()
    root = _root_link(urdf_text)
    tcp_m = [v / 1000.0 for v in sheet["mount"]["tcp_mm"]]

    folder = os.path.join(library, name)
    os.makedirs(os.path.join(folder, "meshes"), exist_ok=True)
    urdf_rel = f"{name}/{name}.urdf"
    files = {
        os.path.join(library, f"{name}.yaml"): tip_sheet(text, gripper, name, tip_mm, urdf_rel),
        os.path.join(library, urdf_rel): tip_urdf(urdf_text, gripper_dir, root, tcp_m,
                                                  "probe_tip.stl", name),
    }
    for path, content in files.items():
        _backup(path)
        tmp = path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            f.write(content)
        os.replace(tmp, path)
    stl = os.path.join(folder, "meshes", "probe_tip.stl")
    shutil.copyfile(mesh, stl)
    return list(files) + [stl]


def _root_link(urdf_text):
    """The one link of the URDF that is no joint's child; ValueError if not exactly one."""
    robot = ET.fromstring(urdf_text)
    links = {link.get("name") for link in robot.findall("link")}
    children = {j.find("child").get("link") for j in robot.findall("joint")}
    roots = sorted(links - children)
    if len(roots) != 1:
        raise ValueError(f"the gripper's URDF has {len(roots)} roots: {roots}")
    return roots[0]


def main(argv=None):
    """Entry point of `make_tip_tool`: write the tool; returns 0, or 1 on an error."""
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--tip-mm", type=float, default=TIP_LEN_MM,
                   help="from the block's centre to the ball's end, measured (default: TIP_LEN_MM, measured)")
    p.add_argument("--library", default=os.environ.get("BARC_TOOL_LIBRARY") or DEFAULT_LIBRARY)
    p.add_argument("--gripper", default="ar4_gripper")
    p.add_argument("--name", default="ar4_gripper_tip")
    a = p.parse_args(argv)
    try:
        for path in make(a.library, a.gripper, a.name, a.tip_mm):
            print(path)
    except (OSError, ValueError, KeyError, ET.ParseError) as exc:
        print(f"make_tip_tool: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
