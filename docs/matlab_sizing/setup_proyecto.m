% setup_proyecto  Añade las rutas del proyecto de simulaciones al path de MATLAB.
%
%   Correr UNA vez por sesión, desde cualquier carpeta:
%       >> setup_proyecto
%
%   Después puedes ejecutar las fases en cualquiera de sus variantes:
%       matlab_es/  fase1_espacio_trabajo, fase2_dinamica_perfiles, fase3_...
%       mlx/        los mismos, como Live Scripts
%
%   Añade las subcarpetas con genpath: comun/ (helpers compartidos), modelo/
%   (arm_config, build_robot, ROS2_URDF), matlab_es/, mlx/, estudios/ y cache/.
%   Por eso los scripts NO construyen rutas para leer: basta con
%   load("datos_fase1.mat") y MATLAB la encuentra en el path. Solo se arman
%   rutas para ESCRIBIR resultados.

raiz = fileparts(mfilename("fullpath"));

rutas = split(string(genpath(raiz)), pathsep);
rutas = rutas(strlength(rutas) > 0);
addpath(strjoin(rutas, pathsep));
fprintf("Rutas del proyecto añadidas.\n  helper: %s\n", which("build_robot"));

% SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
% SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
