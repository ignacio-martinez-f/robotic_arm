% setup_proyecto  Añade las rutas del proyecto de simulaciones al path de MATLAB.
%
%   Correr UNA vez por sesión, desde cualquier carpeta:
%       >> setup_proyecto
%
%   Después puedes ejecutar las fases en cualquiera de sus variantes:
%       matlab_es/  fase1_espacio_trabajo, fase2_dinamica_perfiles, fase3_...
%       matlab_en/  phase1_workspace, phase2_dynamics, phase3_...  (muestra, N chico)
%       mlx/        los mismos, como Live Scripts
%
%   Añade las subcarpetas con genpath: comun/ (helpers compartidos),
%   matlab_en/ (arm_config, build_robot, ROS2_URDF), matlab_es/, mlx/, estudios/
%   y cache/. Por eso los scripts NO construyen rutas para leer: basta con
%   load("datos_fase1.mat") y MATLAB la encuentra en el path. Solo se arman
%   rutas para ESCRIBIR resultados.
%
%   EXCEPCION: matlab_en/common/ NO se agrega. Ahí vive la versión inglesa de
%   los mismos helpers que comun/, con el mismo nombre de archivo; tenerlas a la
%   vez dejaría funciones homónimas en el path. El lado inglés es autocontenido
%   y agrega su propio common/ al ejecutarse.

raiz = fileparts(mfilename("fullpath"));

% matlab_en/common/ queda FUERA del path del proyecto a proposito: contiene la
% version inglesa de los mismos helpers que comun/, con identico nombre de
% archivo. Agregarla dejaria dos funciones homonimas en el path y MATLAB tomaria
% una en silencio. El lado ingles se corre desde matlab_en/, que agrega su
% common/ por si mismo.
rutas = split(string(genpath(raiz)), pathsep);
rutas = rutas(strlength(rutas) > 0);
rutas = rutas(~contains(rutas, fullfile("matlab_en", "common")));
addpath(strjoin(rutas, pathsep));
fprintf("Rutas del proyecto añadidas.\n  helper: %s\n", which("build_robot"));
