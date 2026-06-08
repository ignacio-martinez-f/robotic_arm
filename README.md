# Brazo Robótico

Repositorio del proyecto de brazo robótico (tesis de Ingeniería Civil Mecánica).
Monorepo que agrupa los subproyectos del sistema.

## Estructura

- `comun/` — código compartido entre subproyectos (p. ej. el modelo URDF del brazo).
- `proyectos/`
  - `banco_pruebas/` — banco de 1 motor (NEMA digital twin): firmware + control ROS2.
  - `simulador/` — simulador para identificación de parámetros (en desarrollo).
  - `control_brazo/` — control del brazo completo (futuro).
- `scripts/` — scripts de lanzamiento compartidos.
- `dependencias/` — declaración de dependencias externas (NO se versiona código de terceros).
- `docs/` — documentación de respaldo (BOM, PCB, diagramas).

## Dependencias externas

Este repo no incluye código de terceros (p. ej. el agente micro-ROS).
Ver `dependencias/README.md` para su instalación.
