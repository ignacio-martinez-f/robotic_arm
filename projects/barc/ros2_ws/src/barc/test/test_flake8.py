"""Lo que un lint SI puede ver, y solo eso.

La suite que trae la plantilla de ROS 2 no sirve aqui. Medida sobre este codigo
saca unos doscientos avisos por paquete, y casi todos son desacuerdos de estilo
--comillas dobles frente a simples, orden de imports, D213 frente a D212-- con
convenciones que este repositorio ya sigue de forma consistente. Una prueba que
falla doscientas veces por gusto se desactiva a la semana, y se lleva por
delante la parte que si servia.

Asi que se pide solo lo que senala un DEFECTO y no una preferencia:

  F    nombre indefinido, import o variable sin usar, f-string rota,
       argumento repetido, `assert` sobre una tupla
  E9   error de sintaxis o de tabulacion

Que la distincion no es teorica: `F821 undefined name 'InputRouter'` vivia en
gamepad_driver_node.py, dentro de un `def main` que solo estaba muerto porque
otro `main` de mas abajo lo tapaba. Reordenar los dos habria dejado el nodo sin
arrancar. Costo una revision entera encontrarlo, y esta regla lo dice en un
segundo. El mismo barrido saco tambien un bloque de motion_controller que usaba
un `xyz` cuya asignacion estaba comentada, esperando al que descongelara la
funcion.

Si algun dia hace falta ampliar la seleccion, que sea anadiendo codigos
concretos que hayan cazado algo de verdad, no familias enteras.
"""

import subprocess
import sys
from pathlib import Path


PAQUETE = Path(__file__).resolve().parent.parent

# Solo defectos. Ampliar esto es una decision, no un descuido.
SELECCION = "F,E9"


def test_flake8():
    proceso = subprocess.run(
        [sys.executable, "-m", "flake8",
         "--select", SELECCION,
         "--exclude", "__pycache__,build,install,log",
         str(PAQUETE)],
        capture_output=True, text=True,
    )
    # flake8 escribe un aviso por linea; sin avisos, no escribe nada.
    avisos = [ln for ln in proceso.stdout.splitlines() if ln.strip()]
    assert proceso.returncode == 0, (
        "flake8 encontro %d defecto(s) en %s:\n%s%s"
        % (len(avisos), PAQUETE.name, "\n".join(avisos), proceso.stderr)
    )
