# docs — the arm's design

What was studied and decided to build the arm itself, as opposed to the
software that drives it (`projects/`). In Spanish, as the thesis it belongs to.

| | |
|---|---|
| [`transmisiones.md`](transmisiones.md) | the transmissions of each joint, the motors, and the declared safe working load (SWL) — the reference the URDF's joint limits and `arm_config.m` follow |
| [`matlab_sizing/`](matlab_sizing/) | the MATLAB sizing study: workspace, dynamics and component selection, in three phases |

Documents and figures here are under CC BY 4.0, and the MATLAB code under
Apache-2.0 (see [`../NOTICE`](../NOTICE)).

The bill of materials, the PCB and the wiring diagrams will come here when
they exist; a PCB will be licensed as hardware (CERN-OHL), not CC BY.
