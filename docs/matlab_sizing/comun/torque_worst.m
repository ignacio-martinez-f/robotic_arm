function [req, field] = torque_worst(ml, a, S)
%TORQUE_WORST  Envolvente de torque de peor caso por junta.
%
%   req          = TORQUE_WORST(ml, a, S)   1 x nJ, peor caso sobre las poses de S
%   [req, field] = TORQUE_WORST(...)        field = M x nJ, torque pose por pose
%
%   ml  [kg]      carga util en el TCP
%   a   [rad/s^2] perfil de aceleracion por junta
%   S             salida de torque_terms()
%
%   MODELO
%       tau_i = |gravedad_i| + suma_j |M_ij| * a_j
%
%   Usa la matriz de masa COMPLETA, no su diagonal. El torque de las juntas del
%   final de la cadena lo dicta sobre todo lo que hacen las juntas de atras: el
%   86% del termino inercial de J5 viene de que J2 y J3 aceleren, y solo el 11%
%   de J5 misma. Usar solo la diagonal equivale a suponer que el hombro y el codo
%   estan quietos, que es una hipotesis de operacion, no un detalle numerico.
%
%   ES CONSERVADORA: toma la peor pose del workspace con las seis juntas
%   acelerando en el signo mas desfavorable, dos condiciones que no coinciden en
%   ninguna trayectoria real. El valor realista lo da la Fase 2 con
%   inverseDynamics sobre la trayectoria; el brazo vive entre ambos.
%
%   COMPOSICION (a la SWL, perfil vigente): ~90% del valor es GRAVEDAD en las
%   juntas que mandan (J2 94%, J3 92%, J5 89%); la aceleracion solo agrega ~10%.
%   La excepcion es J1: su eje es vertical, la gravedad le da torque cero en toda
%   pose y su requerimiento es 100% inercial.
%
%   LO QUE NO INCLUYE: terminos de VELOCIDAD (Coriolis y centrifugos), porque es
%   una cota pose a pose sin velocidad asignada. No es, entonces, una cota
%   superior en sentido estricto. Medido sobre la trayectoria de la Fase 2 esos
%   terminos valen 4-7% del pico en las juntas de fuerza, pero el 79% en J1 (que
%   al no tener carga gravitatoria solo tiene inercia y efecto centrifugo). Aun
%   asi la envolvente acota a las seis juntas con holgura: ver la columna
%   Tray_pct_Env de la tabla de banda de la Fase 2, toda por debajo del 100%.
%   A velocidades bastante mayores que las actuales habria que revisarlo en J1.

    Mt    = S.Marm + S.mTool*S.Pt + ml*S.Pl;
    ine   = squeeze(sum(abs(Mt) .* a(:).', 2)).';
    field = abs(S.Garm + S.g*(S.mTool*S.Gt + ml*S.Gl)) + ine;
    req   = max(field, [], 1);
end

% SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
% SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

% SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
% SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
