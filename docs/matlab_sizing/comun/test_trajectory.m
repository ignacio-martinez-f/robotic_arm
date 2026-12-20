function ref = test_trajectory(robot)
%TEST_TRAJECTORY  Trayectoria de prueba compartida por las Fases 2 y 3.
%
%   ref = TEST_TRAJECTORY(robot)
%
%   Circuito cerrado home -> qA -> qB -> home (cierra para que el movimiento y el
%   GIF de la Fase 2 no salten). Devuelve la FORMA de la trayectoria y sus picos
%   medidos a un tiempo de referencia Tref = 1 s.
%
%   POR QUE SOLO LA FORMA: con los waypoints fijos, lo unico elegible es el tiempo
%   total T, y al escalarlo todo escala con potencias distintas:
%
%       q_punto ~ 1/T        q_2puntos ~ 1/T^2        jerk ~ 1/T^3
%
%   Es decir, velocidad y aceleracion NO son independientes: ir al doble de rapido
%   cuadruplica la aceleracion. Por eso los picos se calculan una vez a Tref y
%   traj_time() deriva de ahi el tiempo que respeta AMBOS limites.
%
%   SALIDA
%     ref.wpts       nJ x 4    waypoints del circuito
%     ref.vpkRef     1 x nJ    pico de |q_punto| por junta a Tref   [rad/s]
%     ref.apkRef     1 x nJ    pico de |q_2puntos| por junta a Tref [rad/s^2]
%     ref.vtcpPkRef  1 x 1     pico de velocidad del TCP a Tref     [m/s]
%     ref.Lpath      1 x 1     largo del camino del TCP             [m]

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

    % Picos = el PEOR de los dos perfiles. Si se dimensionara el tiempo solo con
    % el min-jerk, el trapezoidal al mismo T se pasaria del criterio (lo hacia en
    % J4 por un 0.5%). Asi el tiempo derivado vale para ambos perfiles.
    ref.vpkRef = max(max(abs(qdR), [],2),  max(abs(qdTr), [],2)).';
    ref.apkRef = max(max(abs(qddR),[],2),  max(abs(qddTr),[],2)).';

    % Velocidad del TCP y largo del camino (para reportar m/s, no solo rad/s)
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

% SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
% SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
