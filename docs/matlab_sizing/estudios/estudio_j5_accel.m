% estudio_j5_accel  Que cuesta subir la aceleracion de J5 de 2.00 a 2.25 rad/s^2.
%
%   MOTIVO: al encadenar movimientos con blending, Pilz pide 2.11 rad/s^2 de
%   deceleracion en J5 y la rechaza contra el limite de 2.00. La pregunta es si
%   subir ese limite sale caro en el dimensionamiento, o si conviene bajar la
%   exigencia del movimiento.
%
%   El cache dinamico NO depende del perfil de aceleracion (solo del URDF y de la
%   nube de la Fase 1), asi que barrer perfiles es barato.
%
%   Script de estudio. No toca la baseline.

clear; clc;
setup_proyecto;
cfg = arm_config();
D   = dynamics_cache();
S   = torque_terms(cfg, D);

perfiles = { ...
    "B2 actual        [2 1 1 2 2.00 2]", [2.0 1.0 1.0 2.0 2.00 2.0]; ...
    "J5 a 2.25        [2 1 1 2 2.25 2]", [2.0 1.0 1.0 2.0 2.25 2.0]; ...
    "J5 a 2.50        [2 1 1 2 2.50 2]", [2.0 1.0 1.0 2.0 2.50 2.0]; ...
    "todas a 2 (MoveIt) [2 2 2 2 2 2]",  [2.0 2.0 2.0 2.0 2.00 2.0] };

disp("=== TORQUE REQUERIDO A LA SWL DE " + cfg.swl + " kg ===");
fprintf("%-36s", "perfil");
fprintf("%8s", "J1","J2","J3","J4","J5","J6"); fprintf("   %8s\n", "FS_min");

req0 = [];
for k = 1:size(perfiles,1)
    a   = perfiles{k,2};
    req = torque_worst(cfg.swl, a, S);
    fs  = cfg.availJointTorque ./ req;
    if isempty(req0), req0 = req; fs0 = fs; end
    fprintf("%-36s", perfiles{k,1});
    fprintf("%8.3f", req);
    fprintf("   %8.3f\n", min(fs));
end

disp(" ");
disp("=== VARIACION RESPECTO AL PERFIL ACTUAL ===");
for k = 2:size(perfiles,1)
    a   = perfiles{k,2};
    req = torque_worst(cfg.swl, a, S);
    fs  = cfg.availJointTorque ./ req;
    dreq = 100*(req./req0 - 1);
    fprintf("%-36s  d_torque J5 = %+6.2f %%   d_FS_min = %+6.2f %%   FS_min = %.3f\n", ...
            perfiles{k,1}, dreq(5), 100*(min(fs)/min(fs0)-1), min(fs));
end

disp(" ");
disp("=== CAPACIDAD DE CARGA (kg) POR PERFIL ===");
cargas = 0:0.01:2.0;
for k = 1:size(perfiles,1)
    a  = perfiles{k,2};
    cap = 0; crit = "";
    for m = cargas
        req = torque_worst(m, a, S);
        if any(req > cfg.availJointTorque)
            [~, j] = max(req ./ cfg.availJointTorque);
            crit = "J" + j;
            break
        end
        cap = m;
    end
    fprintf("  %-36s capacidad = %.3f kg   (limita %s)\n", perfiles{k,1}, cap, crit);
end

disp(" ");
disp("=== LECTURA ===");
disp("  El termino inercial de J5 lo dominan J2 y J3, no J5 misma, asi que");
disp("  cambiar SOLO a_5 mueve poco el requerimiento. Subir las seis a 2.0");
disp("  (lo que hoy permite joint_limits.yaml de MoveIt) es el cambio que si");
disp("  se nota: el perfil B2 frena hombro y codo a proposito.");

% SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
% SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

% SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
% SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
