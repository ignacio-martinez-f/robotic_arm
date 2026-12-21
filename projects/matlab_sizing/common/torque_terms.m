function S = torque_terms(cfg, D, sel)
%TORQUE_TERMS  Prepare the terms of the worst-case torque envelope.
%
%   S = TORQUE_TERMS(cfg, D)        over every pose in the cache
%   S = TORQUE_TERMS(cfg, D, sel)   over the logical subset sel
%
%   Packs, ready to evaluate at any payload and acceleration profile:
%     S.Garm  arm gravity                  S.Marm  arm mass + rotor inertia
%     S.Gt/Pt GRIPPER terms (fixed)        S.Gl/Pl PAYLOAD terms (per kg)
%
%   Shared by Phases 2 and 3 so the envelope is literally the same function in
%   both. To study a different overhang, recompute S.Gl and S.Pl with
%   load_terms(d, D) and replace them in the struct.

    if nargin < 3 || isempty(sel), sel = true(size(D.Garm,1), 1); end

    Marm = D.Marm;
    for j = 1:cfg.nJ, Marm(j,j,:) = Marm(j,j,:) + cfg.reflInertia(j); end

    [Gt, Pt] = load_terms(cfg.toolCoM,    D);
    [Gl, Pl] = load_terms(cfg.loadOffset, D);

    S = struct("Garm", D.Garm(sel,:), "Marm", Marm(:,:,sel), ...
               "Gt",   Gt(sel,:),     "Pt",   Pt(:,:,sel), ...
               "Gl",   Gl(sel,:),     "Pl",   Pl(:,:,sel), ...
               "mTool", cfg.toolMass, "g", 9.81, "sel", sel);
end

% SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
% SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
