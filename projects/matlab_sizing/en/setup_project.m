% setup_project  Add the sizing-study folders to the MATLAB path.
%
%   The English phases run this themselves, so no manual step is needed. To use
%   the helpers from the command window, run it once per session:
%       >> run("<project>/en/setup_project.m")
%
%   With the project root = parent folder of en/, it adds:
%       model/    with genpath (arm_config, build_robot, ROS2_URDF)
%       common/   shared helpers
%       en/       this folder (English phases)
%   It does NOT add mlx/ (the Live Scripts open from their own folder; adding it
%   would put two copies of every phase on the path) nor cache/ (generated data
%   that dynamics_cache reads and writes by explicit path).
%   Scripts therefore never build paths to READ files: load("workspace_data.mat")
%   is found on the path. Paths are built only to WRITE results.

projRoot = fileparts(fileparts(mfilename("fullpath")));
addpath(genpath(fullfile(projRoot, "model")), ...
        fullfile(projRoot, "common"), ...
        fileparts(mfilename("fullpath")));
fprintf("Project paths added.\n  helper: %s\n", which("build_robot"));
clear projRoot

% SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
% SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
