# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""What a lint CAN see, and only that.

The suite the ROS 2 package template brings does not fit here. On this code it
raises some two hundred warnings per package, nearly all of them disagreements
of style -- double against single quotes, import order, D213 against D212 --
with conventions this repository follows consistently. A test that fails two
hundred times over taste gets switched off within a week, and takes the part
that was useful with it.

So it asks only for what points at a DEFECT, not at a preference:

  F    undefined name, unused import or variable, broken f-string,
       repeated argument, `assert` on a tuple
  E9   syntax or indentation error

The distinction is not theoretical. An undefined name inside a function that
another function of the same name shadows breaks nothing until somebody
reorders the two, and then the node does not start. F821 says so in a second,
without running anything.

If the selection ever has to grow, it grows by specific codes that have caught
something real, never by whole families.
"""

import subprocess
import sys
from pathlib import Path


PACKAGE = Path(__file__).resolve().parent.parent

# Defects only. Widening this is a choice to be made on purpose.
SELECTION = "F,E9"


def test_flake8():
    """Fail with flake8's report if it finds a defect of the selected codes in
    the package.
    """
    result = subprocess.run(
        [sys.executable, "-m", "flake8",
         "--select", SELECTION,
         "--exclude", "__pycache__,build,install,log",
         str(PACKAGE)],
        capture_output=True, text=True,
    )
    # flake8 writes one warning per line; with no warnings it writes nothing.
    warnings = [ln for ln in result.stdout.splitlines() if ln.strip()]
    report = "\n".join(warnings)
    assert result.returncode == 0, (
        f"flake8 found {len(warnings)} defect(s) in {PACKAGE.name}:\n"
        f"{report}{result.stderr}"
    )
