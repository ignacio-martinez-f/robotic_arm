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

Lo que un lint SI puede ver, y solo eso.

La suite que trae la plantilla de paquete de ROS 2 no encaja aqui. Sobre este
codigo saca unos doscientos avisos por paquete, y casi todos son desacuerdos de
estilo -- comillas dobles frente a simples, orden de imports, D213 frente a
D212 -- con convenciones que este repositorio sigue de forma consistente. Una
prueba que falla doscientas veces por gusto se desactiva en una semana, y se
lleva por delante la parte que servia.

Asi que pide solo lo que senala un DEFECTO, no una preferencia:

  F    nombre indefinido, import o variable sin usar, f-string rota,
       argumento repetido, `assert` sobre una tupla
  E9   error de sintaxis o de sangrado

La distincion no es teorica. Un nombre indefinido dentro de una funcion que
otra funcion del mismo nombre tapa no rompe nada hasta que alguien cambia el
orden de las dos, y entonces el nodo no arranca. F821 lo dice en un segundo,
sin ejecutar nada.

Si algun dia la seleccion tiene que crecer, crece con codigos concretos que
hayan cazado algo de verdad, nunca con familias enteras.
"""

import subprocess
import sys
from pathlib import Path


PACKAGE = Path(__file__).resolve().parent.parent

# Defects only. Widening this is a choice to be made on purpose.
# Solo defectos. Ampliar esto es una eleccion que se hace a proposito.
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
    # flake8 escribe un aviso por linea; sin avisos no escribe nada.
    warnings = [ln for ln in result.stdout.splitlines() if ln.strip()]
    report = "\n".join(warnings)
    assert result.returncode == 0, (
        f"flake8 found {len(warnings)} defect(s) in {PACKAGE.name}:\n"
        f"{report}{result.stderr}"
    )
