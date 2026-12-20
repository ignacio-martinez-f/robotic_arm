function [Gp, P] = load_terms(d, D)
%LOAD_TERMS  Terminos de una carga puntual colgada a distancia d de la brida.
%
%   [Gp, P] = LOAD_TERMS(d, D)   d en [m] sobre el eje de la herramienta (+X del
%                                efector); D es la salida de dynamics_cache().
%
%   La carga se modela como MASA PUNTUAL a distancia d de la brida (voladizo del
%   centro de masa del conjunto pinza+objeto). El Jacobiano se traslada al punto
%   de la carga, que es exacto y deja d como variable continua:
%
%       Jp(d) = Jv - skew(r) * Jw          con r = R_ee * [d;0;0]
%
%   Con eso, para una masa m [kg]:
%       tau_gravedad = D.Garm + m*g*Gp                 (M x nJ)
%       matriz masa  = D.Marm + m*P                    (nJ x nJ x M)
%
%   SALIDAS
%       Gp   M x nJ        fila z de Jp -> sensibilidad de gravedad por kg [m]
%       P    nJ x nJ x M   Jp'*Jp -> inercia anadida por kg [m^2]
%
%   POR QUE ASI Y NO SUMANDO MASA AL ESLABON: sumarle masa al "end_efector"
%   coloca la carga en el centro de masa de ESE eslabon (4.3 mm detras de la
%   brida) y no permite estudiar el voladizo, que es la variable de diseno mas
%   sensible del brazo (cada 10 mm cuestan ~35 g de carga util). Ademas deja la
%   Fase 3 consistente con la Fase 2, que ya usaba el Jacobiano.

    r  = pagemtimes(D.Ree, [d; 0; 0]);                  % 3 x 1 x M
    Sk = zeros(3, 3, size(r,3));                        % skew(r), pagina por pagina
    Sk(1,2,:) = -r(3,:,:);  Sk(1,3,:) =  r(2,:,:);
    Sk(2,1,:) =  r(3,:,:);  Sk(2,3,:) = -r(1,:,:);
    Sk(3,1,:) = -r(2,:,:);  Sk(3,2,:) =  r(1,:,:);

    Jp = D.Jv - pagemtimes(Sk, D.Jw);                   % 3 x nJ x M
    Gp = squeeze(Jp(3,:,:)).';                          % M x nJ
    P  = pagemtimes(Jp, 'transpose', Jp, 'none');       % nJ x nJ x M
end

% SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
% SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
