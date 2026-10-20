"""The fitted tool's file: what move_group is started with."""

from barc_utils.fitted import moveit_mappings, read_fitted, write_fitted


def test_round_trip(tmp_path):
    path = str(tmp_path / "fitted_tool.yaml")
    write_fitted("ar4_gripper", [0.1, 0.0, 0.02], [0.0, 0.5, 0.0], path=path)
    got = read_fitted(path)
    assert got == {"name": "ar4_gripper", "tcp_m": [0.1, 0.0, 0.02],
                   "tcp_rpy_rad": [0.0, 0.5, 0.0]}
    assert moveit_mappings(path) == {"tcp_xyz": "0.100000 0.000000 0.020000",
                                     "tcp_rpy": "0.000000 0.500000 0.000000"}


def test_no_tool_is_an_empty_name(tmp_path):
    path = str(tmp_path / "fitted_tool.yaml")
    write_fitted("", [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], path=path)
    assert read_fitted(path)["name"] == ""


def test_missing_or_broken_file_is_the_flange(tmp_path):
    missing = str(tmp_path / "nothing.yaml")
    assert read_fitted(missing) is None
    assert moveit_mappings(missing) == {"tcp_xyz": "0.000000 0.000000 0.000000",
                                        "tcp_rpy": "0.000000 0.000000 0.000000"}
    broken = tmp_path / "broken.yaml"
    broken.write_text("tcp_m: [1, 2]\n")
    assert read_fitted(str(broken)) is None
    broken.write_text("name: [unclosed\n")
    assert read_fitted(str(broken)) is None
