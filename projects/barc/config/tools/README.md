# Tools

The example tool sheets a new BARC installation starts with. A tool is one YAML
file, its *sheet*; the file name is the tool's name. The library BARC reads is
`~/.local/share/barc/tools/`, and this folder is copied there the first time
the tool manager finds no library.

How to write a sheet, the ports, the actions and the Tool tab are in
[`docs/en/barc/tools.md`](../../../../docs/en/barc/tools.md).

## External tools

A tool whose logic is its own runs in its own ROS 2 node, and its sheet says
`driver: external`. The sheet format for it is in the "External tools" section
of [`docs/en/barc/tools.md`](../../../../docs/en/barc/tools.md#external-tools-a-node-of-their-own).
Code comments cite this heading.

## Files

| Path | What it is |
|---|---|
| `ar4_gripper.yaml` | The AR4 servo gripper on pins: one servo output, a safe mode, actions with a value |
| `ar4_gripper/` | Its 3D model: `ar4_gripper.urdf`, `meshes/` and a README with the credits |
| `example_probe.yaml` | A tool that only measures: a distance sensor, a light and a camera stream |
| `example_suction.yaml` | A suction cup: a PWM pump and a vacuum switch |

The arm's ports, which every sheet names, are in
[`../tool_ports.yaml`](../tool_ports.yaml). Examples of external tools are in
the `barc_tool_examples` package.
