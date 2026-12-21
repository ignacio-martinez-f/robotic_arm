function r = attach_payload(robot, mass, offset, name)
%ATTACH_PAYLOAD  Hang a point mass off the end effector, in memory.
%
%   r = ATTACH_PAYLOAD(robot, mass, offset)        name defaults to "payload"
%   r = ATTACH_PAYLOAD(robot, mass, offset, name)
%
%   mass   [kg] point mass
%   offset [m]  overhang along the tool axis (+X of the end effector)
%
%   IT DOES NOT TOUCH THE URDF. It works on a copy of the rigidBodyTree in
%   memory: the file on disk keeps describing the arm without a tool, which is
%   what ROS2 consumes. The payload is a parameter of the study (Phase 3 sweeps
%   it from 0 to 3 kg), so it cannot live in a static file.
%
%   WHY A BODY AND NOT externalForce: externalForce only represents WEIGHT. With
%   the load on an overhang and the arm accelerating, its INERTIA is missing (and
%   the Coriolis terms it generates). Hanging it as a rigid body makes
%   inverseDynamics treat it exactly, and keeps the result consistent with the
%   point-mass model of Phase 3 (see load_terms.m).
%
%   The inertia tensor is zero because a point mass has no inertia of its own
%   about its centre of mass; its whole contribution shows up through the
%   parallel-axis term when the chain is composed, which is what the tree does.

    if nargin < 4 || isempty(name), name = "payload"; end

    r = copy(robot);
    b = rigidBody(char(name));
    b.Mass          = mass;
    b.CenterOfMass  = [0 0 0];
    b.Inertia       = [0 0 0 0 0 0];        % point mass: no inertia of its own

    jnt = rigidBodyJoint(char(name + "_fixed"), "fixed");
    setFixedTransform(jnt, trvec2tform([offset 0 0]));
    b.Joint = jnt;

    addBody(r, b, "end_efector");
end

% SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
% SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
