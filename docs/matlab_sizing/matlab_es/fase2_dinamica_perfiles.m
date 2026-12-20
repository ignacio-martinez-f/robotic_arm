%% FASE 2 - Analisis Dinamico y Perfiles de Movimiento
%  Brazo robotico de 6 GDL (prototipo Usach) - Robotics System Toolbox R2025a
%
%  QUE ENTREGA ESTA FASE
%    * TIEMPO DE CICLO de un movimiento de prueba que respeta a la vez el limite
%      de VELOCIDAD y el perfil de ACELERACION de diseno.
%    * TORQUE requerido por junta a lo largo de la trayectoria (caso REALISTA,
%      con inverseDynamics completo: acoplamiento + Coriolis + carga en voladizo).
%    * La BANDA de dimensionamiento: trayectoria real vs envolvente de peor caso
%      de la Fase 3. El brazo vive entre ambas.
%    * Comparacion de perfiles trapezoidal vs S-curve (min-jerk) en las 6 juntas.
%
%  POR QUE EL TIEMPO NO SE ELIGE, SE DERIVA
%    Con los waypoints fijos, lo unico elegible es el tiempo total T, y al
%    escalarlo la velocidad va como 1/T pero la aceleracion como 1/T^2: no son
%    independientes. Esta fase dimensionaba T mirando SOLO la velocidad, y con
%    ese tiempo la trayectoria pedia 2.58 rad/s^2 mientras la Fase 3 elegia los
%    motores suponiendo 2.0. Ahora ambas condiciones se imponen juntas
%    (ver traj_time.m) y las dos fases describen el mismo brazo.
%
%  CARGA
%    Pinza y objeto se cuelgan del modelo como cuerpos rigidos en su posicion
%    real (attach_payload.m). NO se usa externalForce, que solo representa el
%    peso y perderia la inercia de la carga en voladizo durante la aceleracion.
%    Verificado: coincide con el modelo de Jacobiano de la Fase 3 a 1e-15.
%
%  ENTRADAS
%    * arm_config.m     -> tren, perfil de aceleracion, herramienta y SWL.
%    * dynamics_cache.m -> para la envolvente de peor caso (corre la Fase 1 antes).
%    * URDF             -> masas e inercias (solo lectura aqui).
%
%  COMO CORRER:  corre setup_proyecto una vez, luego la Fase 1, luego este archivo.
%  QUE EDITAR:   el bloque PARAMETROS DE USUARIO. El hardware vive en arm_config.m.

clear; clc; close all;
assert(~isempty(which("build_robot")), "Corre primero 'setup_proyecto' (anade las rutas del proyecto).");

cfg = arm_config();
g   = 9.81;
nJ  = cfg.nJ;

% =======================================================================
%  PARAMETROS DE USUARIO  -  edita aqui
% =======================================================================
payload_kg = cfg.swl;       % [kg] carga util de esta corrida (por defecto, la SWL declarada)

% Visualizacion de la trayectoria (Seccion 1b / 1c)
showArmPoses      = 0;      % 0 = un brazo + camino coloreado (mas limpio). 1-3 = poses estaticas extra
posePercent       = 0.25;   % [0..1] fraccion del recorrido donde se muestra el brazo GRIS (Seccion 1c)
animateTrajectory = true;   % true = animacion en vivo del brazo sobre el camino
exportGif         = true;   % true = ademas guarda un GIF animado junto a este .m
gifSpeed          = 1.0;    % [-]  1.0 = tiempo real; 1.5, 2 = mas rapido para exposicion
gifSize           = [1920 1080];% [W H] px del frame del GIF (escala uniforme, centrado, sin recorte)
% =======================================================================
%  NUCLEO  -  no necesitas editar debajo de esta linea
% =======================================================================
robot  = build_robot();
q0     = homeConfiguration(robot);

% Modelo cargado: pinza fija + carga util, ambas como cuerpos rigidos en voladizo
robotL = attach_payload(robot,  cfg.toolMass, cfg.toolCoM,    "tool");
robotL = attach_payload(robotL, payload_kg,   cfg.loadOffset, "payload");

available = cfg.availJointTorque;
a0        = cfg.jointAccel;

%% 0. Ecos: tren, criterio y masas del URDF
disp("=== Transmision y motores activos (desde arm_config.m) ===");
disp(table(cfg.joints.', cfg.motorModel.', cfg.gearbox.', cfg.belt.', cfg.reduction.', ...
           (cfg.opTorque*100).', cfg.opRPM.', cfg.transEff.', available.', cfg.jointMaxVel_rpm.', a0.', ...
     'VariableNames', {'Junta','Motor','Caja','Correa','Reduccion','OpTorque_Ncm','OpRPM', ...
                       'Efic','DispJunta_Nm','VelJunta_rpm','AcelDiseno'}));
fprintf("Carga de esta corrida: %.2f kg a %.0f mm | pinza %.0f g a %.0f mm\n\n", ...
        payload_kg, 1000*cfg.loadOffset, 1000*cfg.toolMass, 1000*cfg.toolCoM);

linkName = strings(numel(robot.Bodies),1); linkMass = zeros(numel(robot.Bodies),1);
for b = 1:numel(robot.Bodies), linkName(b)=string(robot.Bodies{b}.Name); linkMass(b)=robot.Bodies{b}.Mass; end
disp("=== Masas de eslabon (SOLO LECTURA, desde URDF; editar en ROS2_URDF/) ===");
disp(table(linkName, linkMass, 'VariableNames', {'Eslabon','Masa_kg'}));

%% 1. Trayectoria de prueba: el tiempo se DERIVA de velocidad Y aceleracion
ref = test_trajectory(robot);
[Ttot, limitedBy, vjPk, vtPk, vtMean] = traj_time(ref, cfg);
nWp  = size(ref.wpts,2); nSeg = nWp - 1;
tpts = linspace(0, Ttot, nWp); tvec = linspace(0, Ttot, ref.Ns);

[qT, qdT, qddT]        = trapveltraj(ref.wpts, ref.Ns, "EndTime", Ttot/nSeg);   % trapezoidal
[qM, qdM, qddM, qdddM] = minjerkpolytraj(ref.wpts, tpts, ref.Ns);               % S-curve

limES = replace(limitedBy, ["acceleration" "velocity"], ["aceleracion" "velocidad"]);
fprintf("=== CINEMATICA de la trayectoria de prueba (camino de %.3f m) ===\n", ref.Lpath);
fprintf("Tiempo de ciclo: %.2f s  (limitado por %s)\n", Ttot, limES);
disp(table(vjPk, vtPk, vtMean, ...
     'VariableNames', {'VelJuntaPico_rads','VelTCP_pico_ms','VelTCP_media_ms'}));

% El perfil trapezoidal tiene picos distintos al min-jerk al mismo Ttot: se
% verifica que tampoco se salga del criterio de aceleracion.
apkT = max(abs(qddT),[],2).'; apkM = max(abs(qddM),[],2).';
disp("=== Aceleracion pico por junta vs el perfil de diseno [rad/s^2] ===");
disp(table((1:nJ).', a0.', apkM.', apkT.', (apkM<=a0*1.001).', (apkT<=a0*1.001).', ...
     'VariableNames', {'Junta','AcelDiseno','Pico_Scurve','Pico_Trapez','OK_Scurve','OK_Trapez'}));

% VALIDEZ de la trayectoria vs limites del URDF (waypoints Y sobrepaso)
limURDF = zeros(nJ,2); kk = 0;
for b = 1:numel(robot.Bodies)
    Jt = robot.Bodies{b}.Joint;
    if Jt.Type ~= "fixed", kk = kk + 1; limURDF(kk,:) = Jt.PositionLimits; end
end
qTrajMin = min([qM qT],[],2); qTrajMax = max([qM qT],[],2);
exceeds  = (qTrajMin < limURDF(:,1)) | (qTrajMax > limURDF(:,2));
disp("=== Validez de la trayectoria vs limites de junta [deg] (Excede=1 -> fuera de rango) ===");
disp(table((1:nJ).', rad2deg(limURDF(:,1)), rad2deg(limURDF(:,2)), rad2deg(qTrajMin), rad2deg(qTrajMax), exceeds, ...
     'VariableNames', {'Junta','Lim_inf','Lim_sup','Tray_min','Tray_max','Excede'}));
if any(exceeds)
    warning("La trayectoria excede limites de junta en %s -> esas poses y torques NO son fisicamente validos.", ...
            strjoin("J"+string(find(exceeds).'), ", "));
end

%% 1b. Trayectoria en el workspace, coloreada por manipulabilidad (Yoshikawa combinada)
pTraj = zeros(3,ref.Ns); manipTraj = zeros(1,ref.Ns);
for k = 1:ref.Ns
    qk = qM(:,k).';
    T  = getTransform(robot, qk, "end_efector"); pTraj(:,k) = T(1:3,4);
    Jk = geometricJacobian(robot, qk, "end_efector");
    manipTraj(k) = sqrt(max(det(Jk*Jk.'),0));
end
figure("Name","Trayectoria coloreada por manipulabilidad");
axT = show(robot, q0, "Frames","off", "PreservePlot", false);
hold(axT,"on");
plot3(axT, pTraj(1,:),pTraj(2,:),pTraj(3,:), "-", "Color",[0.3 0.3 0.3], "LineWidth",1.5);
scatter3(axT, pTraj(1,:),pTraj(2,:),pTraj(3,:), 40, manipTraj, "filled");
axis(axT,"equal"); grid(axT,"on"); view(axT,135,18);
xlabel(axT,"X [m]"); ylabel(axT,"Y [m]"); zlabel(axT,"Z [m]");
cb = colorbar(axT); cb.Label.String = "Manipulabilidad de Yoshikawa";
% Reserva margenes para que los labels nunca se recorten (ajusta el EJE, no la
% ventana -> no reintroduce el zoom de axis equal al redimensionar).
drawnow;
ti = axT.TightInset;
L = max(ti(1)+0.02, 0.18); B = max(ti(2)+0.02, 0.16); T = max(ti(4)+0.02, 0.04); R = 0.22;
axT.Position = [L, B, 1-L-R, 1-B-T];
if showArmPoses > 0
    for k = round(linspace(1, ref.Ns, showArmPoses))
        show(robot, qM(:,k).', "Parent", axT, "PreservePlot", true, "Frames", "off");
    end
end
if animateTrajectory || exportGif
    gifFile = fullfile(fileparts(mfilename("fullpath")), "fase2_trayectoria.gif");
    gifStep = 4;
    gifDelay = (gifStep*Ttot/(ref.Ns-1)) / gifSpeed;   % retardo en tiempo real, escalado
    for idx = 1:gifStep:ref.Ns
        show(robot, qM(:,idx).', "Parent", axT, "PreservePlot", false, "FastUpdate", true, "Frames", "off");
        drawnow limitrate;
        if exportGif
            % Letterbox a un lienzo gifSize exacto: escala uniforme y centrado.
            % OJO: imresize(im,sc) redondea el destino HACIA ARRIBA, asi que con
            % ciertos tamanos de frame devolvia 1 px mas que el lienzo, r0/c0
            % caian a -1 y la asignacion indexaba en 0. Se fija el tamano destino
            % a mano y se acota al lienzo -> r0,c0 >= 0 siempre.
            im = frame2im(getframe(gcf));
            sc = min(gifSize(1)/size(im,2), gifSize(2)/size(im,1));
            nw = max(1, min(gifSize(1), floor(sc*size(im,2))));
            nh = max(1, min(gifSize(2), floor(sc*size(im,1))));
            im = imresize(im, [nh nw]);
            canvas = uint8(255*ones(gifSize(2), gifSize(1), 3));
            r0 = floor((gifSize(2)-nh)/2); c0 = floor((gifSize(1)-nw)/2);
            canvas(r0+(1:nh), c0+(1:nw), :) = im;
            [A,map] = rgb2ind(canvas,256);
            if idx==1, imwrite(A,map,gifFile,"gif","LoopCount",Inf,"DelayTime",gifDelay);
            else,      imwrite(A,map,gifFile,"gif","WriteMode","append","DelayTime",gifDelay); end
        end
    end
    if exportGif, fprintf("GIF guardado (%.2fx, ~%.1fs, %dx%d px): %s\n", gifSpeed, Ttot/gifSpeed, gifSize(1), gifSize(2), gifFile); end
end
hold(axT,"off");

%% 1c. Figura de exposicion: camino trazado + un solo brazo GRIS en posePercent
kPose = min(ref.Ns, max(1, round(posePercent*(ref.Ns-1)) + 1));
figure;
axP = show(robot, qM(:,kPose).', "Frames","off", "Collisions","off", "Visuals","on");
set(findobj(axP,"Type","patch"), "FaceColor",[0.72 0.72 0.72], "EdgeColor","none");
hold(axP,"on");
plot3(axP, pTraj(1,:),pTraj(2,:),pTraj(3,:), "-", "Color",[0.85 0.2 0.2], "LineWidth",1.8);
% Waypoints que definen el trayecto (home -> A -> B -> home). Se marcan con la FK
% exacta de qA y qB, no con la muestra mas cercana del camino discretizado.
% Circulos ABIERTOS y dibujados ANTES del marcador de pose: al 30% del recorrido
% el TCP queda a solo 22 mm de A, asi que un marcador relleno lo taparia. Con el
% circulo abierto el punto rojo de la pose queda dentro y se leen los dos.
pA = tform2trvec(getTransform(robot, ref.qA, "end_efector"));
pB = tform2trvec(getTransform(robot, ref.qB, "end_efector"));
plot3(axP, [pA(1) pB(1)], [pA(2) pB(2)], [pA(3) pB(3)], "o", ...
      "MarkerEdgeColor","k", "MarkerFaceColor","none", "MarkerSize",11, "LineWidth",1.3);
scatter3(axP, pTraj(1,kPose),pTraj(2,kPose),pTraj(3,kPose), 50, [0.85 0.2 0.2], "filled");
% La "A" va bajo-derecha del circulo (alineacion left + top): al 30% del recorrido
% el brazo gris pasa justo por ahi y a la derecha-centro la letra queda encima.
text(axP, pA(1),pA(2),pA(3), "  A", "FontWeight","bold", "FontSize",10, ...
     "HorizontalAlignment","left", "VerticalAlignment","top");
text(axP, pB(1),pB(2),pB(3), "   B", "FontWeight","bold", "FontSize",10);
grid(axP,"on"); view(axP,135,18);
xlabel(axP,"X [m]"); ylabel(axP,"Y [m]"); zlabel(axP,"Z [m]");
% show() fija limites manuales al brazo; reajusta a TODO el contenido
axis(axP,"auto"); axis(axP,"equal");
hold(axP,"off");

%% 2. Dinamica inversa a lo largo de cada perfil (carga adjunta al modelo)
tauT = zeros(nJ, ref.Ns); tauM = zeros(nJ, ref.Ns);
for k = 1:ref.Ns
    tauM(:,k) = inverseDynamics(robotL, qM(:,k).', qdM(:,k).', qddM(:,k).').';
    tauT(:,k) = inverseDynamics(robotL, qT(:,k).', qdT(:,k).', qddT(:,k).').';
end
reqTraj = max(abs(tauM), [], 2).';        % peor caso a lo largo de la trayectoria

%% 3. LA BANDA: trayectoria realista vs envolvente de peor caso (Fase 3)
D = dynamics_cache();
Senv = torque_terms(cfg, D);
reqEnv = torque_worst(payload_kg, a0, Senv);
disp("=== BANDA DE DIMENSIONAMIENTO [N*m] ===");
disp(table((1:nJ).', reqTraj.', reqEnv.', available.', (available./reqTraj).', (available./reqEnv).', ...
           (100*reqTraj./reqEnv).', ...
     'VariableNames', {'Junta','Trayectoria','Envolvente','Disponible','FS_tray','FS_env','Tray_pct_Env'}));
fprintf(['LECTURA: "Trayectoria" es el caso realista (esta trayectoria concreta, con\n' ...
         'acoplamiento y Coriolis reales). "Envolvente" es la cota conservadora de la\n' ...
         'Fase 3 (peor pose del workspace con las seis juntas acelerando en el peor\n' ...
         'signo). El diseno se ancla en la envolvente: si el brazo cumple ahi, cumple\n' ...
         'cualquier trayectoria. La trayectoria de prueba usa el %.0f%% de esa cota en\n' ...
         'su junta critica.\n\n'], max(100*reqTraj./reqEnv));

%% 4. Figura: trapezoidal vs S-curve (las 6 juntas, una sola imagen)
%  Version ES (tesis): vel/acel/jerk juntas y SIN titulos (el caption va en LaTeX);
%  la magnitud y unidad van en el ylabel de cada columna.
figure("Name","Perfiles: trapezoidal vs S-curve","Position",[80 40 950 1100]);
for j = 1:nJ
    bottom = (j == nJ);
    vlo=min([qdT(j,:) qdM(j,:)]);   vhi=max([qdT(j,:) qdM(j,:)]);   vp=0.08*max(vhi-vlo,eps);
    alo=min([qddT(j,:) qddM(j,:)]); ahi=max([qddT(j,:) qddM(j,:)]); ap=0.08*max(ahi-alo,eps);
    jlo=min(qdddM(j,:));            jhi=max(qdddM(j,:));            jp=0.08*max(jhi-jlo,eps);
    subplot(nJ,3,(j-1)*3+1);
      plot(tvec,qdT(j,:),"-",tvec,qdM(j,:),"--","LineWidth",1.1); grid on; ylabel(sprintf("J%d [rad/s]",j));
      xlim([0 Ttot]); ylim([vlo-vp vhi+vp]);
      if j==1, legend("Trapez.","S-curve","Location","best"); end
      if bottom, xlabel("t [s]"); end
    subplot(nJ,3,(j-1)*3+2);
      plot(tvec,qddT(j,:),"-",tvec,qddM(j,:),"--","LineWidth",1.1); grid on; ylabel(sprintf("J%d [rad/s^2]",j));
      xlim([0 Ttot]); ylim([alo-ap ahi+ap]);
      if bottom, xlabel("t [s]"); end
    subplot(nJ,3,(j-1)*3+3);
      plot(tvec,qdddM(j,:),"--","LineWidth",1.1); grid on; ylabel(sprintf("J%d [rad/s^3]",j));
      xlim([0 Ttot]); ylim([jlo-jp jhi+jp]);
      if bottom, xlabel("t [s]"); end
end

%% 5. Figura: torque CON SIGNO a lo largo de la trayectoria
%  Con signo y no en magnitud: el signo dice hacia que lado empuja cada junta y
%  deja ver los cruces por cero, que son las inversiones de sentido -donde el
%  backlash y la friccion seca se hacen notar-. En |tau| esos cruces aparecen
%  como rebotes contra el eje y esa informacion se pierde.
%  Sin lineas de torque disponible aqui: las de J2 (+-28.6 N*m) estirarian el eje
%  casi al triple del rango util y aplastarian las demas curvas contra el cero.
%  La comparacion contra lo disponible vive en la figura de banda y en las tablas.
figure("Name","Torque de junta durante la trayectoria");
hT = plot(tvec, tauM.', "LineWidth", 1.2); grid on; hold on;
yline(0, "-", "Color", [0.75 0.75 0.75]);           % referencia de cambio de sentido
% Instantes en que el efector alcanza los waypoints. minjerkpolytraj interpola
% POR los waypoints en los tiempos dados, asi que caen exactamente en tpts.
xline(tpts(2), "--", "A", "Color",[0.35 0.35 0.35], "LabelVerticalAlignment","bottom", ...
      "LabelOrientation","horizontal");   % etiqueta derecha, no alineada con la linea
xline(tpts(3), "--", "B", "Color",[0.35 0.35 0.35], "LabelVerticalAlignment","bottom", ...
      "LabelOrientation","horizontal");
xlabel("t [s]"); ylabel("Torque de junta [N*m]");
lo = min(tauM(:)); hi = max(tauM(:)); mg = 0.08*max(hi-lo, eps);
xlim([0 Ttot]); ylim([lo-mg hi+mg]);                % encuadre ajustado a los datos
legend(hT, cfg.joints, "Location","eastoutside");   % solo las 6 curvas, no el yline
hold off;

%% 6. Figura: la banda por junta
%  Escala LINEAL a proposito. J6 queda visualmente en cero y esta bien que asi
%  sea: sin herramienta montada, el ultimo eslabon es el efector desnudo (20.6 g)
%  y su inercia es despreciable frente al resto, de modo que su torque requerido
%  (~1e-4 N*m) no participa del dimensionamiento. Una escala log lo haria parecer
%  comparable a las demas juntas y estiraria el eje cinco decadas para nada.
figure("Name","Banda de dimensionamiento por junta");
bar([reqTraj.' reqEnv.' available.']); grid on;
set(gca,"XTickLabel",cfg.joints);
ylabel("Torque de junta [N*m]");
legend("Trayectoria (realista)","Envolvente (conservadora)","Disponible","Location","northeast");

%% 7. Tabla: torque referido al eje del motor
motorReq = reqEnv ./ (cfg.reduction .* cfg.transEff);
disp("=== Torque POR MOTOR [N*cm] (envolvente, referido al eje antes de la reduccion) ===");
disp(table((1:nJ).', (motorReq*100).', (cfg.opTorque*100).', (cfg.opTorque./motorReq).', cfg.opRPM.', ...
    'VariableNames', {'Motor','Req_Ncm','Op_Ncm','Margen','rpm_op'}));
fprintf("La capacidad de carga y los factores de seguridad se calculan en la FASE 3.\n");

% SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
% SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

% SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
% SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
