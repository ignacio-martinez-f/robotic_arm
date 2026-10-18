"""barc_utils.paths: the three sources of resolve(), in order, and the share count.

The share directory is replaced by a made-up one, so what is checked is the
arithmetic and the order of the sources, whatever machine and workspace the
test runs in.
"""

import os

import pytest

import barc_utils.paths as paths

UMBRELLA = os.path.abspath(os.path.join(os.sep, "somewhere", "umbrella"))
FAKE_SHARE = os.path.join(UMBRELLA, "robotic_arm", "projects", "barc", "ros2_ws",
                          "install", "barc", "share", "barc")
ENV = "ARM_TEST_LIBRARY"


@pytest.fixture(autouse=True)
def fake_install(monkeypatch):
    monkeypatch.setattr(paths, "get_package_share_directory",
                        lambda package: FAKE_SHARE)
    monkeypatch.delenv("ARM_EXTERNAL_ROOT", raising=False)
    monkeypatch.delenv(ENV, raising=False)


def test_repo_and_external_tree_from_the_share_directory():
    assert paths.repo_root() == os.path.join(UMBRELLA, "robotic_arm")
    assert paths.external_root() == os.path.join(UMBRELLA, "robotic_arm_external")
    assert paths.external_path("barc", "routes") == os.path.join(
        UMBRELLA, "robotic_arm_external", "barc", "routes")


def test_external_root_variable_wins(monkeypatch, tmp_path):
    monkeypatch.setenv("ARM_EXTERNAL_ROOT", str(tmp_path))
    assert paths.external_path("barc") == os.path.join(str(tmp_path), "barc")
    # The repo does not move with it: it is where the workspace was built.
    assert paths.repo_root() == os.path.join(UMBRELLA, "robotic_arm")


def test_resolve_parameter_first(monkeypatch, tmp_path):
    monkeypatch.setenv(ENV, str(tmp_path / "from_env"))
    assert paths.resolve("~/from_param", ENV, "barc", "routes") == \
        os.path.join(os.path.expanduser("~"), "from_param")


def test_resolve_variable_second(monkeypatch, tmp_path):
    monkeypatch.setenv(ENV, str(tmp_path / "from_env"))
    assert paths.resolve("", ENV, "barc", "routes") == str(tmp_path / "from_env")


def test_resolve_relative_values_are_made_absolute(monkeypatch, tmp_path):
    monkeypatch.chdir(tmp_path)
    assert paths.resolve("lib", ENV, "barc") == str(tmp_path / "lib")
    monkeypatch.setenv(ENV, "other")
    assert paths.resolve("", ENV, "barc") == str(tmp_path / "other")


def test_resolve_external_tree_last():
    assert paths.resolve("", ENV, "barc", "tools.yaml") == os.path.join(
        UMBRELLA, "robotic_arm_external", "barc", "tools.yaml")
