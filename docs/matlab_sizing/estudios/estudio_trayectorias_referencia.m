%% Estudio - Trayectorias de referencia para la dinámica (Fase 2)
%  A) PEOR CASO DINÁMICO (cota por junta): gravedad peor en todo el workspace
%     + inercia efectiva máxima × aceleración pico de un swing de rango completo
%     a la velocidad límite del motor. Cota conservadora, desacoplada de tiempos.
%  B) CÍRCULO en el espacio: centro = punto de mejor manipulabilidad; radio =
%     hasta el punto más bajo del workspace (se reduce si la IK no alcanza).
%  Usa el mismo modelo de motor/disponible que la Fase 2. Correr setup_proyecto
%  y antes la Fase 1 (datos_fase1.mat).

clear; clc; close all;
assert(~isempty(which("build_robot")), "Corre primero 'setup_proyecto'.");
projDir = fileparts(which("build_robot"));
robot = build_robot(); nJ = numel(homeConfiguration(robot)); ee = "end_efector"; g = 9.81;

% --- Motor / disponible: desde la FUENTE UNICA (arm_config.m) ---
%  Antes estos numeros estaban escritos a mano aqui y ya habian divergido de la
%  configuracion real: reduccion de J4 27 en vez de 26.85 (el 27:1 es el nominal
%  comercial; 26.85 es el ratio exacto de la PG27) y eficiencias 0.855/0.88 en
%  vez de 0.893/0.80. El estudio estaba calculando con un brazo que ya no existe.
cfg             = arm_config();
reduction       = cfg.reduction;
motor_op_torque = cfg.opTorque;
trans_eff       = cfg.transEff;
available       = cfg.availJointTorque;
motor_rpm       = cfg.opRPM;
joint_max_vel   = cfg.jointMaxVel;

% Límites de junta (del URDF)
ll = zeros(1,nJ); ul = zeros(1,nJ);
for j = 1:nJ, L = robot.Bodies{j}.Joint.PositionLimits; ll(j)=L(1); ul(j)=L(2); end

% Configuraciones del workspace (Fase 1). Sin construir rutas: setup_proyecto ya
% puso todas las carpetas en el path, asi que load la encuentra sola.
S = load("datos_fase1.mat", "qall","pts","metodos");
qall = S.qall; M = size(qall,1);

%% A) PEOR CASO DINÁMICO: TODO el workspace vs solo BUENA MANIPULABILIDAD
manip  = S.metodos(1).val;                       % Yoshikawa combinada
pctMin = 50;                                      % "buena" = manip >= percentil 50 (mitad superior)
good   = manip >= prctile(manip, pctMin);
fprintf("Zona de buena manipulabilidad (>= pct %d): %d/%d configs (%.0f%%)\n", ...
        pctMin, nnz(good), M, 100*nnz(good)/M);

% Gravedad peor por junta (todo el workspace y solo zona buena)
base = zeros(M,nJ);
for i = 1:M, base(i,:) = gravityTorque(robot, qall(i,:)); end
grav_all  = max(abs(base), [], 1);
grav_zone = max(abs(base(good,:)), [], 1);

% Inercia efectiva máxima (subsample de todo y de la zona buena)
gi = find(good);
Imax_all  = maxInertia(robot, qall(randperm(M, min(3000,M)), :), nJ);
Imax_zone = maxInertia(robot, qall(gi(randperm(numel(gi), min(3000,numel(gi)))), :), nJ);

% Aceleración pico de un swing de rango completo a la velocidad límite (igual en ambos)
Drange   = ul - ll;
qdd_peak = 5.7735 * Drange ./ (1.875*Drange./joint_max_vel).^2;

tau_all  = grav_all  + Imax_all  .* qdd_peak;
tau_zone = grav_zone + Imax_zone .* qdd_peak;

T_all = table((1:nJ).', grav_all.', tau_all.', available.', (available./tau_all).', (tau_all./reduction*100).', ...
    'VariableNames', {'Junta','Grav','Tau_peor','Disp','Margen','ReqMot_Ncm'});
T_zone = table((1:nJ).', grav_zone.', tau_zone.', available.', (available./tau_zone).', (tau_zone./reduction*100).', ...
    'VariableNames', {'Junta','Grav','Tau_peor','Disp','Margen','ReqMot_Ncm'});
disp("=== A1) PEOR CASO - TODO el workspace [Tau en N*m, ReqMot en N*cm] ===");  disp(T_all);
disp("=== A2) PEOR CASO - solo BUENA manipulabilidad [N*m / N*cm] ===");        disp(T_zone);

%% B) CÍRCULO centrado en el punto de mejor manipulabilidad
manipC = S.metodos(1).val;                 % Yoshikawa combinada
[~, ib] = max(manipC); C = S.pts(ib,:);    % punto de mejor manipulabilidad
Rbest = hypot(C(1),C(2)); Zbest = C(3);
Zmin  = min(S.pts(:,3));
center = [Rbest, 0, Zbest];                % en el plano XZ (Y=0)

ik = inverseKinematics(RigidBodyTree=robot);
ik.SolverParameters.AllowRandomRestart = false;
w  = [0 0 0 1 1 1];                        % solo posición
Nc = 120; th = linspace(0, 2*pi, Nc).';
r  = Zbest - Zmin;                         % radio: hasta el punto más bajo del WS

for intento = 1:6                          % achicar hasta que la IK alcance "hasta donde dé"
    ptsC = center + r*[cos(th) zeros(Nc,1) sin(th)];
    qc = zeros(Nc, nJ); qg = homeConfiguration(robot); ok = true;
    for k = 1:Nc
        [qg, info] = ik(ee, trvec2tform(ptsC(k,:)), w, qg);
        qc(k,:) = qg;
        if info.PoseErrorNorm > 1e-3, ok = false; end
    end
    if ok, break; else, r = r*0.85; end
end

% Torque cuasi-estático (dibujo lento) y manipulabilidad a lo largo del círculo
tauc = zeros(nJ, Nc); mc = zeros(Nc,1);
for k = 1:Nc
    tauc(:,k) = gravityTorque(robot, qc(k,:)).';
    J = geometricJacobian(robot, qc(k,:), ee); mc(k) = sqrt(max(det(J*J.'),0));
end
tauc_max = max(abs(tauc), [], 2).';
fprintf("\nCírculo: centro [R=%.2f, Z=%.2f] m, radio=%.3f m (Zmin=%.2f, alcanzable=%d)\n", ...
        Rbest, Zbest, r, Zmin, ok);
TabCirc = table((1:nJ).', tauc_max.', available.', (available./tauc_max).', ...
    (tauc_max./reduction*100).', (motor_op_torque*100).', ...
    'VariableNames', {'Junta','ReqJunta_Nm','DispJunta_Nm','Margen','ReqMotor_Ncm','OpMotor_Ncm'});
disp("=== B) CÍRCULO - torque cuasi-estático por junta y por motor ===");
disp(TabCirc);

% Figura: círculo sobre la proyección XZ del workspace, coloreado por manipulabilidad
figure;
scatter(S.pts(:,1), S.pts(:,3), 3, [0.85 0.85 0.85], "filled"); hold on;
scatter(ptsC(:,1), ptsC(:,3), 22, mc, "filled");
plot(Rbest, Zbest, "kp", "MarkerSize", 14, "MarkerFaceColor", "y");
hold off; axis equal; grid on; xlabel("X [m]"); ylabel("Z [m]");
cb = colorbar; cb.Label.String = "Manipulabilidad (Yoshikawa)";

save(fullfile(fileparts(mfilename("fullpath")), "datos_trayectorias_ref.mat"), ...
     "tau_all","tau_zone","grav_all","grav_zone","good","qdd_peak","center","r","qc","tauc_max","mc","-v7.3");
fprintf("Guardado: datos_trayectorias_ref.mat\n");

%% Helper local: inercia efectiva máxima por junta (diagonal de M(q))
function Im = maxInertia(robot, Q, nJ)
    D = zeros(size(Q,1), nJ);
    for i = 1:size(Q,1)
        D(i,:) = diag(massMatrix(robot, Q(i,:))).';
    end
    Im = max(D, [], 1);
end

% SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
% SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

% SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
% SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
