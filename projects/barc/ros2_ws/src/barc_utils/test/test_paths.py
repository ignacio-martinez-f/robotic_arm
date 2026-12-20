# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""barc_utils.paths: the data folder's three sources, resolve()'s order, and
the share count.

The share directory and the home are replaced by made-up ones, so what is
checked is the arithmetic and the order of the sources, whatever machine and
workspace the test runs in.
"""

import os

import pytest

import barc_utils.paths as paths

UMBRELLA = os.path.abspath(os.path.join(os.sep, "somewhere", "umbrella"))
FAKE_SHARE = os.path.join(UMBRELLA, "robotic_arm", "projects", "barc", "ros2_ws",
                          "install", "barc_utils", "share", "barc_utils")
ENV = "BARC_TEST_LIBRARY"


@pytest.fixture(autouse=True)
def fake_install(monkeypatch, tmp_path):
    monkeypatch.setattr(paths, "get_package_share_directory",
                        lambda package: FAKE_SHARE)
    monkeypatch.setenv("HOME", str(tmp_path / "home"))
    for var in ("BARC_DATA_DIR", "XDG_DATA_HOME", ENV):
        monkeypatch.delenv(var, raising=False)


def home(*parts):
    return os.path.join(os.path.expanduser("~"), *parts)


def test_repo_from_the_share_directory():
    assert paths.repo_root() == os.path.join(UMBRELLA, "robotic_arm")


def test_data_folder_is_the_xdg_default():
    assert paths.data_root() == home(".local", "share", "barc")
    assert paths.data_path("routines") == home(".local", "share", "barc", "routines")


def test_xdg_data_home_is_honoured(monkeypatch, tmp_path):
    monkeypatch.setenv("XDG_DATA_HOME", str(tmp_path / "xdg"))
    assert paths.data_root() == str(tmp_path / "xdg" / "barc")


def test_data_dir_variable_wins(monkeypatch, tmp_path):
    monkeypatch.setenv("XDG_DATA_HOME", str(tmp_path / "xdg"))
    monkeypatch.setenv("BARC_DATA_DIR", str(tmp_path / "mine"))
    assert paths.data_path("tools.yaml") == str(tmp_path / "mine" / "tools.yaml")
    # The repo does not move with it: it is where the workspace was built.
    assert paths.repo_root() == os.path.join(UMBRELLA, "robotic_arm")


def test_resolve_parameter_first(monkeypatch, tmp_path):
    monkeypatch.setenv(ENV, str(tmp_path / "from_env"))
    assert paths.resolve("~/from_param", ENV, "routines") == home("from_param")


def test_resolve_variable_second(monkeypatch, tmp_path):
    monkeypatch.setenv(ENV, str(tmp_path / "from_env"))
    assert paths.resolve("", ENV, "routines") == str(tmp_path / "from_env")


def test_resolve_relative_values_are_made_absolute(monkeypatch, tmp_path):
    monkeypatch.chdir(tmp_path)
    assert paths.resolve("lib", ENV, "routines") == str(tmp_path / "lib")
    monkeypatch.setenv(ENV, "other")
    assert paths.resolve("", ENV, "routines") == str(tmp_path / "other")


def test_resolve_data_folder_last():
    assert paths.resolve("", ENV, "tools.yaml") == home(".local", "share", "barc", "tools.yaml")
