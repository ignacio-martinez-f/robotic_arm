function [T, limitedBy, vpk, vtcpPk, vtcpMean] = traj_time(ref, cfg, a, velMargin)
%TRAJ_TIME  Execution time that respects BOTH velocity and acceleration.
%
%   [T, limitedBy, vpk, vtcpPk, vtcpMean] = TRAJ_TIME(ref, cfg, a, velMargin)
%
%   ref        output of test_trajectory()
%   a          acceleration profile [rad/s^2] (defaults to cfg.jointAccel)
%   velMargin  slack over the velocity limit (defaults to 1.02)
%
%   WHY IT EXISTS: with the waypoints fixed, the only free choice is the total
%   time T, and velocity and acceleration do not scale together
%   (q_dot ~ 1/T but q_ddot ~ 1/T^2). Sizing the time from the velocity limit
%   alone therefore lets the acceleration peak land wherever it wants, which
%   would not match the profile Phase 3 sizes the motors for. Imposing both
%   conditions and keeping the stricter one makes the criterion single-valued,
%   so Phases 2 and 3 describe the same arm.
%
%       T_vel   = max_j ( vpk_j / vmax_j ) * velMargin       (q_dot  ~ 1/T)
%       T_accel = max_j sqrt( apk_j / a_j )                  (q_ddot ~ 1/T^2)
%       T       = max(T_vel, T_accel)

    if nargin < 3 || isempty(a),         a         = cfg.jointAccel; end
    if nargin < 4 || isempty(velMargin), velMargin = 1.02;           end

    Tv = max(ref.vpkRef ./ cfg.jointMaxVel) * velMargin;
    Ta = max(sqrt(ref.apkRef ./ a));

    if Ta > Tv, T = Ta; limitedBy = "acceleration";
    else,       T = Tv; limitedBy = "velocity";
    end

    vpk      = max(ref.vpkRef) / T;      % [rad/s] joint velocity peak
    vtcpPk   = ref.vtcpPkRef   / T;      % [m/s]   TCP velocity peak
    vtcpMean = ref.Lpath       / T;      % [m/s]   mean TCP velocity
end

% SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
% SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
