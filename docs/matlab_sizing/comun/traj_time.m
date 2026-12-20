function [T, limitedBy, vpk, vtcpPk, vtcpMean] = traj_time(ref, cfg, a, velMargin)
%TRAJ_TIME  Tiempo de ejecucion que respeta velocidad Y aceleracion.
%
%   [T, limitedBy, vpk, vtcpPk, vtcpMean] = TRAJ_TIME(ref, cfg, a, velMargin)
%
%   ref        salida de test_trajectory()
%   a          perfil de aceleracion [rad/s^2] (por defecto cfg.jointAccel)
%   velMargin  holgura sobre el limite de velocidad (por defecto 1.02)
%
%   POR QUE EXISTE: la Fase 2 dimensionaba el tiempo mirando SOLO la velocidad.
%   Con ese tiempo, el pico de aceleracion de la trayectoria de prueba resultaba
%   2.58 rad/s^2, mientras la Fase 3 dimensionaba los motores suponiendo 2.0: las
%   dos fases describian brazos distintos. Imponiendo las dos condiciones y
%   quedandose con la mas restrictiva, el criterio queda unico.
%
%       T_vel  = max_j ( vpk_j / vmax_j ) * velMargin        (q_punto ~ 1/T)
%       T_acel = max_j sqrt( apk_j / a_j )                   (q_2puntos ~ 1/T^2)
%       T      = max(T_vel, T_acel)

    if nargin < 3 || isempty(a),         a         = cfg.jointAccel; end
    if nargin < 4 || isempty(velMargin), velMargin = 1.02;           end

    Tv = max(ref.vpkRef ./ cfg.jointMaxVel) * velMargin;
    Ta = max(sqrt(ref.apkRef ./ a));

    % Token en ingles (es un identificador, no un mensaje): cada fase lo traduce
    % al mostrarlo, para que las versiones EN y ES impriman en su idioma.
    if Ta > Tv, T = Ta; limitedBy = "acceleration";
    else,       T = Tv; limitedBy = "velocity";
    end

    vpk      = max(ref.vpkRef) / T;      % [rad/s] pico de velocidad de junta
    vtcpPk   = ref.vtcpPkRef   / T;      % [m/s]   pico de velocidad del TCP
    vtcpMean = ref.Lpath       / T;      % [m/s]   velocidad media del TCP
end

% SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
% SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
