function [req, field] = torque_worst(ml, a, S)
%TORQUE_WORST  Worst-case torque envelope per joint.
%
%   req          = TORQUE_WORST(ml, a, S)   1 x nJ, worst case over the poses in S
%   [req, field] = TORQUE_WORST(...)        field = M x nJ, torque pose by pose
%
%   ml  [kg]      payload at the TCP
%   a   [rad/s^2] acceleration profile per joint
%   S             output of torque_terms()
%
%   MODEL
%       tau_i = |gravity_i| + sum_j |M_ij| * a_j
%
%   It uses the FULL mass matrix, not its diagonal. The torque on the joints at
%   the end of the chain is dictated mostly by what the joints behind them do:
%   86% of the inertial term of J5 comes from J2 and J3 accelerating, and only
%   11% from J5 itself. Using the diagonal alone amounts to assuming the shoulder
%   and elbow stand still, which is an operating hypothesis, not a numerical
%   detail.
%
%   IT IS CONSERVATIVE: it takes the worst pose in the workspace with all six
%   joints accelerating in the least favourable sign, two conditions that never
%   coincide in a real trajectory. The realistic value comes from Phase 2, with
%   inverseDynamics along the trajectory; the arm lives between the two.
%
%   COMPOSITION (at the SWL, current profile): about 90% of the value is GRAVITY
%   on the joints that dominate (J2 94%, J3 92%, J5 89%); acceleration adds only
%   about 10%. J1 is the exception: its axis is vertical, gravity gives it zero
%   torque in every pose, and its requirement is 100% inertial.
%
%   WHAT IT LEAVES OUT: VELOCITY terms (Coriolis and centrifugal), because this
%   is a pose-by-pose bound with no velocity assigned. It is not, then, an upper
%   bound in the strict sense. Measured along the Phase 2 trajectory those terms
%   are worth 4-7% of the peak on the load-bearing joints, but 79% on J1 (which,
%   carrying no gravity load, has only inertia and centrifugal effect). Even so
%   the envelope bounds all six joints with slack: see the Traj_pct_Env column of
%   the band table in Phase 2, all of it below 100%. At speeds well above those
%   of the Phase 2 trajectory this would need revisiting on J1.

    Mt    = S.Marm + S.mTool*S.Pt + ml*S.Pl;
    ine   = squeeze(sum(abs(Mt) .* a(:).', 2)).';
    field = abs(S.Garm + S.g*(S.mTool*S.Gt + ml*S.Gl)) + ine;
    req   = max(field, [], 1);
end

% SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
% SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
