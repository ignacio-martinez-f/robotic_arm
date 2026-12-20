function [robot, ax] = build_robot(showModel, plotTitle, rotation)
%BUILD_ROBOT  Import the arm URDF and, optionally, display it.
%
%   robot = BUILD_ROBOT()                   the model (arm_no_tool.urdf)
%   [robot,ax] = BUILD_ROBOT(true)          also draws it (silver, no frames)
%   [robot,ax] = BUILD_ROBOT(true,"Title")
%   [robot,ax] = BUILD_ROBOT(true,"Title",false)   without rotate3d
%
%   Construction: returns a rigidBodyTree with DataFormat="row" and gravity
%   set (inverseDynamics/gravityTorque REQUIRE row/column). Shared helper for
%   the three phases (matlab_es/, mlx/) and the studies.
%
%   Display (showModel=true): draws ONLY the meshes, in silver, without the TF
%   frame triads (Frames="off"), and returns the axes handle (ax) so a point
%   cloud can be overlaid. DRAG with the mouse to orbit; pass rotation=false to
%   skip rotate3d (e.g. inside a Live Script with embedded figures).

    if nargin < 1 || isempty(showModel), showModel = false; end
    if nargin < 2,                       plotTitle = "";    end
    if nargin < 3 || isempty(rotation),  rotation  = true;  end

    %% --- Model construction ---
    thisDir = fileparts(mfilename("fullpath"));
    urdfDir = fullfile(thisDir, "ROS2_URDF");

    urdfFile = fullfile(urdfDir, "arm_no_tool.urdf");

    % Mesh resolution: the URDF references
    %   package://arm_description/meshes/visual/<link>.stl
    % importrobot STRIPS the "package://.../" prefix and looks for
    % "meshes/visual/<link>.stl" relative to the MeshPath folders. The meshes
    % are not copied here: they are BARC's own, in barc_description, three
    % levels up in the repo (docs/matlab_sizing/modelo -> the repo root). Only
    % the visuals need them; masses and inertias come from the URDF.
    barcDescription = fullfile(thisDir, "..", "..", "..", "projects", "barc", ...
                               "ros2_ws", "src", "barc_description");
    robot = importrobot(urdfFile, ...
        "MeshPath",   {urdfDir, barcDescription}, ...
        "DataFormat", "row");

    % The URDF does not define gravity, so set it here (otherwise it stays [0 0 0]).
    robot.Gravity = [0 0 -9.81];

    %% --- Optional display ---
    ax = [];
    if showModel
        % Frames="off" removes the TF triads; Collisions="off" leaves only visuals.
        ax = show(robot, "Frames", "off", "Collisions", "off", "Visuals", "on");

        % Uniform silver colour across the meshes.
        set(findobj(ax, "Type", "patch"), ...
            "FaceColor", [0.75 0.75 0.75], "EdgeColor", "none");

        axis(ax, "equal"); grid(ax, "on"); view(ax, 135, 25);
        xlabel(ax, "X [m]"); ylabel(ax, "Y [m]"); zlabel(ax, "Z [m]");

        % Drag-to-rotate (skip inside a Live Script with embedded figures).
        if rotation
            rotate3d(ancestor(ax, "figure"), "on");
        end

        if strlength(plotTitle) > 0
            title(ax, plotTitle);
        end
    end
end

% SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
% SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

% SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
% SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
