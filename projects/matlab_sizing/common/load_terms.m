function [Gp, P] = load_terms(d, D)
%LOAD_TERMS  Terms of a point load hanging d metres from the flange.
%
%   [Gp, P] = LOAD_TERMS(d, D)   d in [m] along the tool axis (+X of the end
%                                effector); D is the output of dynamics_cache().
%
%   The load is modelled as a POINT MASS at a distance d from the flange (the
%   overhang of the combined gripper+object centre of mass). The Jacobian is
%   translated to the load point, which is exact and keeps d as a continuous
%   variable:
%
%       Jp(d) = Jv - skew(r) * Jw          with r = R_ee * [d;0;0]
%
%   With that, for a mass m [kg]:
%       gravity torque = D.Garm + m*g*Gp                (M x nJ)
%       mass matrix    = D.Marm + m*P                   (nJ x nJ x M)
%
%   OUTPUTS
%       Gp   M x nJ        row z of Jp -> gravity sensitivity per kg [m]
%       P    nJ x nJ x M   Jp'*Jp -> added inertia per kg [m^2]
%
%   WHY NOT JUST ADD MASS TO THE LINK: adding mass to "end_efector" places the
%   load at the centre of mass of THAT link (4.3 mm behind the flange) and gives
%   no way to study the overhang, which is the most sensitive design variable of
%   the arm (every 10 mm costs about 35 g of payload). Phase 3 sweeps the load,
%   so it needs the overhang as a free parameter.

    r  = pagemtimes(D.Ree, [d; 0; 0]);                  % 3 x 1 x M
    Sk = zeros(3, 3, size(r,3));                        % skew(r), page by page
    Sk(1,2,:) = -r(3,:,:);  Sk(1,3,:) =  r(2,:,:);
    Sk(2,1,:) =  r(3,:,:);  Sk(2,3,:) = -r(1,:,:);
    Sk(3,1,:) = -r(2,:,:);  Sk(3,2,:) =  r(1,:,:);

    Jp = D.Jv - pagemtimes(Sk, D.Jw);                   % 3 x nJ x M
    Gp = squeeze(Jp(3,:,:)).';                          % M x nJ
    P  = pagemtimes(Jp, 'transpose', Jp, 'none');       % nJ x nJ x M
end

% SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
% SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
