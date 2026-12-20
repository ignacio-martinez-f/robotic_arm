function S = torque_terms(cfg, D, sel)
%TORQUE_TERMS  Prepara los terminos de la envolvente de torque de peor caso.
%
%   S = TORQUE_TERMS(cfg, D)        sobre todas las poses del cache
%   S = TORQUE_TERMS(cfg, D, sel)   sobre el subconjunto logico sel
%
%   Empaqueta, listos para evaluar a cualquier carga y perfil de aceleracion:
%     S.Garm  gravedad del brazo            S.Marm  masa del brazo + inercia de rotor
%     S.Gt/Pt terminos de la PINZA (fijos)  S.Gl/Pl terminos de la CARGA (por kg)
%
%   Compartido por las Fases 2 y 3 para que la envolvente sea literalmente la
%   misma funcion en ambas. Para estudiar otro voladizo, recalcula S.Gl y S.Pl
%   con load_terms(d, D) y reemplazalos en la estructura.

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
