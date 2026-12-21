% update_urdf_masses  Write the measured link masses of the prototype into
%   model/ROS2_URDF/arm_no_tool.urdf (the only URDF of the study) and scale the
%   inertia of each link by the mass ratio (same shape, new mass). Idempotent:
%   when the URDF already holds these masses the ratio is 1 and nothing changes.
%   Re-imports the model at the end and prints the masses as a check.
%   Run es/setup_proyecto.m or en/setup_project.m first.
%
%   The table below is the measured mass of each link, with each motor (and its
%   gearbox, where it has one) attributed to its parent link:
%     upper_arm: 2.156 + (2.0 - 0.83) = 3.326 kg, with the 2.0 kg M3 unit
%                (23HS22-2804D + EG23-G20)
%     elbow:     1.392 + (0.6 - 0.45) = 1.542 kg, with the 0.6 kg M4 unit
%                (17HS15-1684S-PG27)
%     wrist:     1.4914 kg, with the 0.58 kg M6 motor (17HS24-2104S)

% Measured mass per link [kg], in the order of the names above.
links = ["base_link","shoulder","upper_arm","elbow","forearm","wrist","end_efector"];
newM  = [5.179,      3.809,     3.326,      1.542,  1.579,    1.4914,  0.0206];   % kg

urdfDir  = fullfile(fileparts(which("build_robot")), "ROS2_URDF");
archivos = ["arm_no_tool.urdf"];

for f = archivos
    fp  = fullfile(urdfDir, f);
    txt = fileread(fp);
    for i = 1:numel(links)
        blk = regexp(txt, "(?s)<link name=""" + links(i) + """>.*?</link>", "match", "once");
        if isempty(blk), continue; end                     % e.g. a tool link absent from the no-tool URDF
        oldM = str2double(regexp(blk, '<mass value="([-\d.eE+]+)"', "tokens", "once"));
        if isnan(oldM) || oldM <= 0, continue; end
        ratio = newM(i) / oldM;
        blk2 = regexprep(blk,  '(<mass value=")[-\d.eE+]+("/>)', ['$1' num2str(newM(i),'%.6g') '$2']);
        blk2 = regexprep(blk2, '(ixx|iyy|izz|ixy|iyz|ixz)="([-\d.eE+]+)"', ...
                               '$1="${num2str(str2double($2)*ratio,''%.6g'')}"');
        txt = strrep(txt, blk, blk2);
    end
    fid = fopen(fp, 'w'); fprintf(fid, '%s', txt); fclose(fid);
    fprintf("Updated: %s\n", f);
end

% Check: re-import the model and list the masses
robot = build_robot();
fprintf("\nCheck (arm_no_tool.urdf):\n");
for b = 1:numel(robot.Bodies)
    fprintf("  %-12s mass = %.4f kg\n", robot.Bodies{b}.Name, robot.Bodies{b}.Mass);
end

% SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
% SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
