% setup_proyecto  Añade las rutas del proyecto de simulaciones al path de MATLAB.
%
%   Correr UNA vez por sesión, desde cualquier carpeta:
%       >> setup_proyecto
%
%   Después puedes ejecutar las fases (es/) y los estudios (studies/).
%
%   Añade, con la raíz del proyecto = carpeta madre de es/:
%       model/    con genpath (arm_config, build_robot, ROS2_URDF)
%       common/   helpers compartidos
%       es/       esta carpeta (fases en español)
%       studies/  estudios laterales
%   NO añade mlx/ (los Live Scripts se abren desde su propia carpeta; añadirla
%   dejaría dos copias de cada fase en el path) ni cache/ (solo contiene datos
%   generados que dynamics_cache lee y escribe por ruta explícita).
%   Por eso los scripts NO construyen rutas para leer: basta con
%   load("datos_fase1.mat") y MATLAB la encuentra en el path. Solo se arman
%   rutas para ESCRIBIR resultados.

proyRaiz = fileparts(fileparts(mfilename("fullpath")));
addpath(genpath(fullfile(proyRaiz, "model")), ...
        fullfile(proyRaiz, "common"), ...
        fileparts(mfilename("fullpath")), ...
        fullfile(proyRaiz, "studies"));
fprintf("Rutas del proyecto añadidas.\n  helper: %s\n", which("build_robot"));
clear proyRaiz

% SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
% SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
