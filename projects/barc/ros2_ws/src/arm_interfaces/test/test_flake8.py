# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""What a lint CAN see, and only that.

The same selection as every other package here: defects, not preferences.

  F    undefined name, unused import or variable, broken f-string,
       repeated argument, `assert` on a tuple
  E9   syntax or indentation error

The only Python in this package is its tests, and a test with an undefined
name fails for the wrong reason or, inside a branch that never runs, never
fails at all.
"""

import subprocess
import sys
from pathlib import Path


PACKAGE = Path(__file__).resolve().parent.parent

# Defects only. Widening this is a choice to be made on purpose.
SELECTION = "F,E9"


def test_flake8():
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
