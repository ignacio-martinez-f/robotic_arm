# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""barc_utils.link_env: the shipped projects/barc/config/link.env parses, and so do its shapes.

The shipped file is read from the source tree, the same one
projects/barc/scripts/arm_stack.sh sources, so a row bash accepts and Python does not
fails here and not on the operator's screen.
"""

import os

import pytest

from barc_utils.link_env import load, read_env

SHIPPED = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                       *([os.pardir] * 4), "config", "link.env")


def test_shipped_file():
    env = load(SHIPPED)
    assert env.agent_udp_port == 8888
    assert env.agent_address == "192.168.4.2"
    assert env.arm_network == "ArmNet"
    ch343 = env.serial_chips["1a86:55d3"]
    assert (ch343.chip, ch343.baud, ch343.stty) == ("CH343", 921600, "-hupcl")
    cp210x = env.serial_chips["10c4:ea60"]
    assert (cp210x.chip, cp210x.baud, cp210x.stty) == ("CP210x", 921600, "")


def test_quoted_values_and_comments(tmp_path):
    f = tmp_path / "link.env"
    f.write_text('# comment\n\nA=1\nB="two words"\nC="\nrow one\nrow two\n"\n')
    assert read_env(str(f)) == {"A": "1", "B": "two words",
                                "C": "\nrow one\nrow two\n"}


def test_unclosed_quote_raises(tmp_path):
    f = tmp_path / "link.env"
    f.write_text('SERIAL_CHIPS="\n1a86:55d3 CH343 115200 -\n')
    with pytest.raises(ValueError, match="never closed"):
        read_env(str(f))


def test_bad_chip_row_raises(tmp_path):
    f = tmp_path / "link.env"
    f.write_text('SERIAL_CHIPS="\n1a86:55d3 CH343 fast -\n"\n'
                 'AGENT_UDP_PORT=8888\nARM_NETWORK=ArmNet\n'
                 'AGENT_ADDRESS=192.168.4.2\n')
    with pytest.raises(ValueError, match="SERIAL_CHIPS row"):
        load(str(f))


def test_missing_key_raises(tmp_path):
    f = tmp_path / "link.env"
    f.write_text("AGENT_UDP_PORT=8888\n")
    with pytest.raises(ValueError, match="missing SERIAL_CHIPS, ARM_NETWORK"):
        load(str(f))
