function ref = test_trajectory(robot)
%TEST_TRAJECTORY  Test trajectory shared by Phases 2 and 3.
%
%   ref = TEST_TRAJECTORY(robot)
%
%   Closed circuit home -> qA -> qB -> home (it closes so the motion, and the GIF
%   of Phase 2, do not jump). It returns the SHAPE of the trajectory and its
%   peaks, measured at a reference time Tref = 1 s.
%
%   WHY ONLY THE SHAPE: with the waypoints fixed, the only free choice is the
%   total time T, and scaling it scales everything with different powers:
%
%       q_dot ~ 1/T        q_ddot ~ 1/T^2        jerk ~ 1/T^3
%
%   That is, velocity and acceleration are NOT independent: going twice as fast
%   quadruples the acceleration. So the peaks are computed once at Tref and
%   traj_time() derives from them the time that respects BOTH limits.
%
%   OUTPUT
%     ref.wpts       nJ x 4    waypoints of the circuit
%     ref.vpkRef     1 x nJ    peak |q_dot| per joint at Tref   [rad/s]
%     ref.apkRef     1 x nJ    peak |q_ddot| per joint at Tref  [rad/s^2]
%     ref.vtcpPkRef  1 x 1     peak TCP velocity at Tref        [m/s]
%     ref.Lpath      1 x 1     TCP path length                  [m]

    ref.Tref = 1.0;
    ref.Ns   = 1000;

    q0 = homeConfiguration(robot);
    ref.qA = [ pi/2,  0.90, -0.45,  pi/2,  1.00,  pi/2];
    ref.qB = [-pi/4, -0.30,  1.00, -pi/2, -0.80,  0.00];
    ref.wpts = [q0; ref.qA; ref.qB; q0].';

    nSeg = size(ref.wpts,2) - 1;
    [qR, qdR, qddR]  = minjerkpolytraj(ref.wpts, ...
        linspace(0, ref.Tref, size(ref.wpts,2)), ref.Ns);
    [~,  qdTr, qddTr] = trapveltraj(ref.wpts, ref.Ns, "EndTime", ref.Tref/nSeg);

    % Peaks = the WORSE of the two profiles. Sizing the time from the min-jerk
    % profile alone lets the trapezoidal one exceed the criterion at that same T,
    % so taking the maximum makes the derived time valid for both profiles.
    ref.vpkRef = max(max(abs(qdR), [],2),  max(abs(qdTr), [],2)).';
    ref.apkRef = max(max(abs(qddR),[],2),  max(abs(qddTr),[],2)).';

    % TCP velocity and path length (to report m/s, not only rad/s)
    vt = zeros(1,ref.Ns); p = zeros(3,ref.Ns);
    for k = 1:ref.Ns
        qk = qR(:,k).';
        J  = geometricJacobian(robot, qk, "end_efector");
        vt(k) = norm(J(4:6,:)*qdR(:,k));
        T = getTransform(robot, qk, "end_efector"); p(:,k) = T(1:3,4);
    end
    ref.vtcpPkRef = max(vt);
    ref.Lpath     = sum(vecnorm(diff(p,1,2), 2, 1));
end

% SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
% SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
