%% Estudio - Efecto del límite superior de J2 en el espacio de trabajo (45 vs 90 grados)
%  Compara workspace y manipulabilidad con J2 hasta 45 grados (baseline) vs 90
%  grados, SIN tocar el URDF: el límite se sobrescribe en el rigidBodyTree.
%  Motivo: la duda de dimensionamiento del motor que limitaba J2 a 45 quedó
%  descartada por la Fase 2 (margen de torque amplio). Correr setup_proyecto antes.

clear; clc; close all;
assert(~isempty(which("build_robot")), "Corre primero 'setup_proyecto'.");
studyDir = fileparts(mfilename("fullpath"));

eeName = "end_efector"; N = 15000;
casosDeg = [45 90];                 % límite superior de J2 [grados]
res = struct();

for c = 1:numel(casosDeg)
    robot = build_robot();
    for i = 1:numel(robot.Bodies)        % sobrescribir el límite de joint_2
        if strcmp(robot.Bodies{i}.Joint.Name, 'joint_2')
            robot.Bodies{i}.Joint.PositionLimits = [-0.610865, deg2rad(casosDeg(c))];
        end
    end
    rng(0);                              % mismas muestras en ambos casos (comparación limpia)
    pts = zeros(N,3); manip = zeros(N,1);
    for k = 1:N
        q = randomConfiguration(robot);
        T = getTransform(robot, q, eeName);
        J = geometricJacobian(robot, q, eeName);
        pts(k,:) = T(1:3,4).';
        manip(k) = sqrt(max(det(J*J.'), 0));
    end
    shp = alphaShape(pts(:,1), pts(:,2), pts(:,3));
    res(c).deg = casosDeg(c); res(c).pts = pts; res(c).manip = manip; res(c).Vol = volume(shp);
    fprintf("J2 hasta %2d grados : volumen=%.4f m^3 | manip media=%.4g | casi-singular=%.1f%%\n", ...
        casosDeg(c), res(c).Vol, mean(manip), 100*mean(manip < 0.05*max(manip)));
end

% Figura comparativa: nubes lado a lado, coloreadas por manipulabilidad
figure("Name","Límite J2: 45 vs 90 grados");
for c = 1:numel(casosDeg)
    subplot(1,2,c);
    scatter3(res(c).pts(:,1), res(c).pts(:,2), res(c).pts(:,3), 4, res(c).manip, "filled");
    axis equal; grid on; view(135,25);
    xlabel("X [m]"); ylabel("Y [m]"); zlabel("Z [m]");
    title(sprintf("J2 hasta %d grados (V=%.3f m^3)", res(c).deg, res(c).Vol));
end

save(fullfile(studyDir, "datos_estudio_j2_90.mat"), "res", "-v7.3");
fprintf("Guardado: datos_estudio_j2_90.mat\n");

% SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
% SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

% SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
% SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
