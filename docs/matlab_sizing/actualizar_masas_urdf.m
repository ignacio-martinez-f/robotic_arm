% actualizar_masas_urdf  Escribe las masas reales del prototipo en el URDF de
%   matlab (ambas variantes) y escala la inercia de cada eslabón por la razón
%   de masa (misma forma, masa nueva). Idempotente. Verifica al final.
%   Correr setup_proyecto antes.
%
%   Mapeo nombre(usuario) -> link URDF (traducción directa). La muñeca medida
%   incluía el efector: aquí ya van separadas (wrist = 1.382 - m_efector).
%
%   NOTA (modelo v3, CAD final): el URDF ya viene con estas masas horneadas y
%   con CoM/inercia del CAD nuevo. Correr esto es idempotente (razón = 1); solo
%   hace falta si se vuelve a exportar el URDF crudo desde el CAD.

% Masas config FINAL 2026-06-18 (atribución motor->eslabón padre):
%   upper_arm (M3 23HS22-2804D+EG23-G20 = 2.0 kg) -> 2.156 + (2.0-0.83) = 3.326
%   elbow     (M4 17HS15-1684S-PG27   = 0.6 kg) -> 1.392 + (0.6-0.45) = 1.542
%   wrist     (M6 17HS24-2104S        = 0.58 kg)-> 1.392... = 1.4914
links = ["base_link","shoulder","upper_arm","elbow","forearm","wrist","end_efector"];
newM  = [5.179,      3.809,     3.326,      1.542,  1.579,    1.4914,  0.0206];   % kg

urdfDir  = fullfile(fileparts(which("build_robot")), "ROS2_URDF");
archivos = ["arm_no_tool.urdf"];

for f = archivos
    fp  = fullfile(urdfDir, f);
    txt = fileread(fp);
    for i = 1:numel(links)
        blk = regexp(txt, "(?s)<link name=""" + links(i) + """>.*?</link>", "match", "once");
        if isempty(blk), continue; end                     % p.ej. tool no está en no_tool
        oldM = str2double(regexp(blk, '<mass value="([-\d.eE+]+)"', "tokens", "once"));
        if isnan(oldM) || oldM <= 0, continue; end
        ratio = newM(i) / oldM;
        blk2 = regexprep(blk,  '(<mass value=")[-\d.eE+]+("/>)', ['$1' num2str(newM(i),'%.6g') '$2']);
        blk2 = regexprep(blk2, '(ixx|iyy|izz|ixy|iyz|ixz)="([-\d.eE+]+)"', ...
                               '$1="${num2str(str2double($2)*ratio,''%.6g'')}"');
        txt = strrep(txt, blk, blk2);
    end
    fid = fopen(fp, 'w'); fprintf(fid, '%s', txt); fclose(fid);
    fprintf("Actualizado: %s\n", f);
end

% Verificación: reimportar y listar masas
robot = build_robot();
fprintf("\nVerificación (arm_no_tool.urdf):\n");
for b = 1:numel(robot.Bodies)
    fprintf("  %-12s masa = %.4f kg\n", robot.Bodies{b}.Name, robot.Bodies{b}.Mass);
end

% SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
% SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

% SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
% SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
