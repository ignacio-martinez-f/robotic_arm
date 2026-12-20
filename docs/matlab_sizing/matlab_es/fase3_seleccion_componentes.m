%% FASE 3 - Seleccion de Componentes (carga util, perfiles, cajas, tolerancias)
%  Brazo robotico de 6 GDL (prototipo Usach) - Robotics System Toolbox R2025a
%
%  QUE ENTREGA ESTA FASE  (las decisiones que dimensionaron el tren)
%    1. CARGA UTIL del brazo con la herramienta real, y el FACTOR DE SEGURIDAD
%       de la junta critica. Un solo FS (de torque) + su equivalente en carga.
%    2. PERFILES DE ACELERACION: que carga, que voladizo y que tiempo de ciclo
%       compra cada criterio cinematico. Es la tabla que fija cfg.jointAccel.
%    3. PRESUPUESTO DE VOLADIZO: cuanto puede sobresalir el centro de masa del
%       conjunto pinza+objeto, que es la variable de diseno mas sensible.
%    4. ENVELOPE de operacion por junta (velocidad y techo de aceleracion).
%    5. SERVICIO de las cajas + LIMITE DE CORRIENTE necesario para que el propio
%       motor no pueda romper su reductor.
%    6. BACKLASH -> error de posicion y orientacion en el TCP.
%    7. SENSIBILIDAD del dimensionamiento a la zona de operacion.
%
%  MODELO DE CARGA (ver load_terms.m)
%    El URDF no tiene herramienta, asi que pinza y objeto son masas puntuales a
%    una distancia de la brida sobre el eje de la herramienta. Su gravedad e
%    inercia entran por el Jacobiano trasladado al punto de la carga, no sumando
%    masa al eslabon: eso permite estudiar el voladizo como variable continua y
%    deja la Fase 3 consistente con la Fase 2.
%
%  MODELO DE INERCIA
%    tau_i = |gravedad_i| + suma_j |M_ij| * a_j
%    Se usa la matriz de masa COMPLETA, no solo su diagonal: el torque de las
%    juntas del final de la cadena lo dicta sobre todo lo que hacen las juntas de
%    atras (el 86% del termino inercial de J5 viene de que J2 y J3 aceleren, solo
%    el 11% de J5 misma). Es CONSERVADORA: supone la peor pose del workspace con
%    las seis juntas acelerando en el signo mas desfavorable, dos condiciones que
%    no coinciden en ninguna trayectoria real. La Fase 2 calcula el caso realista
%    con inverseDynamics sobre la trayectoria; el brazo vive entre ambos.
%
%    NO es el caso estatico: la gravedad es solo el primer termino. Pero a la SWL
%    resulta ser ~90% del total en las juntas que mandan (J2 94%, J3 92%, J5 89%),
%    porque el brazo esta limitado por gravedad, no por inercia. La excepcion es
%    J1: eje vertical, gravedad nula en toda pose, requerimiento 100% inercial.
%    Tampoco incluye terminos de VELOCIDAD (Coriolis y centrifugos), asi que no es
%    cota superior en sentido estricto; ver torque_worst.m.
%
%  ENTRADAS
%    * arm_config.m     -> tren, perfil de aceleracion, herramienta y SWL.
%    * dynamics_cache.m -> precalculo sobre la nube de la Fase 1 (corre la Fase 1 antes).
%    * URDF             -> masas/inercias (solo lectura; editar en el URDF).
%
%  COMO CORRER:  corre setup_proyecto una vez, luego la Fase 1, luego este archivo.
%  QUE EDITAR:   el bloque PARAMETROS DE USUARIO. El hardware vive en arm_config.m.

clear; clc; close all;
assert(~isempty(which("build_robot")),   "Corre primero 'setup_proyecto' (anade las rutas del proyecto).");
assert(~isempty(which("dynamics_cache")),"No se encuentra dynamics_cache.m en el path.");

cfg = arm_config();
g   = 9.81;
nJ  = cfg.nJ;

% =======================================================================
%  PARAMETROS DE USUARIO  -  edita aqui
% =======================================================================
fsTargets   = [1.10 1.15 1.20 1.30];   % [-]  factores de seguridad de TORQUE a tabular
massSweep   = [0.076 0.100 0.125 0.150 0.200];   % [kg] masas de pinza a tabular
offsetSweep = [0.030 0.040 0.050 0.060 0.080 0.100];  % [m] posiciones de la carga a tabular

% Perfiles de aceleracion a comparar. Familia A = uniforme, familia B = solo
% hombro y codo reducidos (la muñeca no vale la pena frenarla: bajar a5 a cero
% recupera 0.03 kg, bajar a2 y a3 recupera 0.22 kg).
accProfiles = { ...
  "A1  todas 2.00",              [2 2 2 2 2 2];
  "A2  todas 1.50",              [1.5 1.5 1.5 1.5 1.5 1.5];
  "A3  todas 1.00",              [1 1 1 1 1 1];
  "A4  todas 0.75",              [.75 .75 .75 .75 .75 .75];
  "A5  todas 0.50",              [.5 .5 .5 .5 .5 .5];
  "B1  J2,J3 1.50 | resto 2.00", [2 1.5 1.5 2 2 2];
  "B2  J2,J3 1.00 | resto 2.00", [2 1 1 2 2 2];
  "B3  J2,J3 0.75 | resto 2.00", [2 .75 .75 2 2 2];
  "B4  J2,J3 0.50 | resto 2.00", [2 .5 .5 2 2 2] };

zonePercentiles = [0 25 50 75];        % [%] percentiles de manipulabilidad para el estudio de zona
% =======================================================================
%  NUCLEO  -  no necesitas editar debajo de esta linea
% =======================================================================
available = cfg.availJointTorque;
a0        = cfg.jointAccel;            % perfil de diseno vigente
mTool     = cfg.toolMass;
robot     = build_robot();
ref       = test_trajectory(robot);

D = dynamics_cache();                  % Garm, Marm, Jv, Jw, Ree sobre la nube de la Fase 1
M = size(D.Garm,1);

F = torque_terms(cfg, D);              % terminos sobre TODAS las poses

% --- Reduccion del conjunto de poses para los barridos ---------------------
%  Los barridos evaluan el peor caso cientos de veces sobre 100 000 poses. Solo
%  las poses cercanas al maximo pueden ser el argmax, asi que se conserva el 1%
%  superior de cada junta (sin carga y con carga alta, con el perfil mas exigente
%  de los estudiados) y se VALIDA que el resultado coincide con el conjunto
%  completo antes de usarlo.
[~, tauLo] = torque_worst(0.0, 2*ones(1,nJ), F);
[~, tauHi] = torque_worst(2.0, 2*ones(1,nJ), F);
keep = false(M,1);
for j = 1:nJ
    keep = keep | tauLo(:,j) >= prctile(tauLo(:,j),99) | tauHi(:,j) >= prctile(tauHi(:,j),99);
end
S = torque_terms(cfg, D, keep);        % terminos solo sobre las poses criticas
capFull = payload_capacity(a0, F, available);
capSub  = payload_capacity(a0, S, available);
assert(abs(capFull-capSub) < 1e-3, "El subconjunto de poses no reproduce el peor caso completo.");
fprintf("Poses: %d totales -> %d criticas (%.1f%%). Capacidad identica: %.4f kg.\n", ...
        M, nnz(keep), 100*nnz(keep)/M, capFull);

%% 0. Ecos: tren, criterio de diseno y masas del URDF
disp("=== Tren de transmision (desde arm_config.m) ===");
disp(table(cfg.joints.', cfg.motorModel.', cfg.gearboxModel.', cfg.reduction.', ...
           available.', cfg.reflInertia.', cfg.jointAccel.', ...
     'VariableNames', {'Junta','Motor','Caja','Reduccion','DispJunta_Nm','InerciaRotorRefl','AcelDiseno'}));
fprintf("Criterio de diseño: perfil de aceleracion = %s rad/s^2\n", mat2str(a0));
fprintf("Herramienta: pinza %.0f g con CoM a %.0f mm | carga a %.0f mm de la brida\n", ...
        1000*mTool, 1000*cfg.toolCoM, 1000*cfg.loadOffset);
fprintf("SWL declarada: %.2f kg\n\n", cfg.swl);

linkName = strings(numel(robot.Bodies),1); linkMass = zeros(numel(robot.Bodies),1);
for b = 1:numel(robot.Bodies), linkName(b)=string(robot.Bodies{b}.Name); linkMass(b)=robot.Bodies{b}.Mass; end
disp("=== Masas de eslabon (SOLO LECTURA, desde URDF) ===");
disp(table(linkName, linkMass, 'VariableNames', {'Eslabon','Masa_kg'}));

%% 1. Carga util y factor de seguridad en la SWL declarada
[cap, jCrit, capJoint] = payload_capacity(a0, F, available);
reqSWL   = torque_worst(cfg.swl, a0, F);
fsTorque = min(available./reqSWL);
fsLoad   = cap / cfg.swl;

%  Dos niveles de lectura: el FS de CARGA es la cifra global del brazo (la que se
%  declara), el FS de TORQUE es el detalle junta por junta (donde vive la fisica).
fprintf("=== FACTOR DE SEGURIDAD DEL BRAZO (nivel global) ===\n");
disp(table(cfg.swl, cap, string("J"+jCrit), fsLoad, fsTorque, ...
     'VariableNames', {'SWL_declarada_kg','Capacidad_kg','JuntaCritica','FS_carga','FS_torque_critico'}));

fprintf("=== FACTOR DE SEGURIDAD POR JUNTA a la SWL de %.2f kg (nivel de detalle) ===\n", cfg.swl);
disp(table((1:nJ).', reqSWL.', available.', (available./reqSWL).', capJoint.', (capJoint/cfg.swl).', ...
     'VariableNames', {'Junta','Req_Nm','Disp_Nm','FS_torque','CargaMax_kg','FS_carga'}));
tau0     = torque_worst(0, a0, F);                 % torque sin carga (solo brazo + pinza)
beta     = tau0(jCrit) / available(jCrit);      % fraccion del techo que consume el brazo
fprintf("A la SWL de %.2f kg:  FS de TORQUE = %.3f  |  FS de CARGA = %.3f\n", cfg.swl, fsTorque, fsLoad);
fprintf(['RELACION entre ambos (no son el mismo numero):\n' ...
         '   FS_torque = 1 / ( beta + (1-beta)/FS_carga ),  beta = tau_sin_carga/tau_disponible = %.3f\n' ...
         '   Coinciden solo si beta = 0, es decir si el brazo no pesara. El de carga\n' ...
         '   es SIEMPRE mas optimista. Convencion de esta memoria: se CALCULA en\n' ...
         '   torque (donde vive la fisica) y se REPORTA en carga (lenguaje de la SWL).\n'], beta);
fprintf("   Comprobacion: 1/(beta+(1-beta)/FS_carga) = %.3f  vs  FS_torque medido = %.3f\n\n", ...
        1/(beta + (1-beta)/fsLoad), fsTorque);

%% 2. Carga de trabajo para cada factor de seguridad objetivo
fprintf("=== CARGA DE TRABAJO para un FS de TORQUE objetivo ===\n");
swlT = zeros(numel(fsTargets),1);
for k = 1:numel(fsTargets)
    swlT(k) = payload_capacity(a0, S, available/fsTargets(k));
end
disp(table(fsTargets.', swlT, (cap./swlT), ...
     'VariableNames', {'FS_torque_objetivo','SWL_kg','FS_carga_equivalente'}));

%% 3. Perfiles de aceleracion: que compra cada criterio cinematico
%  Columnas: carga util, voladizo admisible a la SWL, tiempo de ciclo de la
%  trayectoria de prueba y velocidades resultantes. Es la tabla que justifica
%  cfg.jointAccel.
nP = size(accProfiles,1);
pName = strings(nP,1); pCap = zeros(nP,1); pVol = zeros(nP,1);
pT = zeros(nP,1); pLim = strings(nP,1); pVj = zeros(nP,1); pVt = zeros(nP,1); pVm = zeros(nP,1);
for p = 1:nP
    a = accProfiles{p,2};
    pName(p) = accProfiles{p,1};
    pCap(p)  = payload_capacity(a, S, available);
    pVol(p)  = overhang_budget(a, cfg.swl, S, D, keep, cfg, available);
    [pT(p), pLim(p), pVj(p), pVt(p), pVm(p)] = traj_time(ref, cfg, a);
end
pLim = replace(pLim, ["acceleration" "velocity"], ["aceleracion" "velocidad"]);
fprintf("=== PERFILES DE ACELERACION (trayectoria de prueba: camino de %.3f m) ===\n", ref.Lpath);
disp(table(pName, pCap, 1000*pVol, pT, pLim, pVj, pVt, pVm, ...
     'VariableNames', {'Perfil','CargaUtil_kg','Voladizo_mm','T_ciclo_s','Limitada_por', ...
                       'VelJunta_rads','VelTCP_pico','VelTCP_media'}));
fprintf(['LECTURA: la familia B domina a la A. Frenar hombro y codo casi no alarga el\n' ...
         'ciclo (el cronometro lo pone otra junta) pero compra carga; frenar TODO cuesta\n' ...
         'tiempo proporcionalmente. Perfil vigente: %s.\n\n'], mat2str(a0));

%% 4. Presupuesto de voladizo y de masa de pinza
fprintf("=== SENSIBILIDAD AL VOLADIZO (perfil vigente, pinza de %.0f g) ===\n", 1000*mTool);
capOff = zeros(numel(offsetSweep),1);
for k = 1:numel(offsetSweep)
    [Gk, Pk] = load_terms(offsetSweep(k), D);
    Sk = S; Sk.Gl = Gk(keep,:); Sk.Pl = Pk(:,:,keep);
    capOff(k) = payload_capacity(a0, Sk, available);
end
% Costo normalizado a 10 mm (el barrido no tiene paso uniforme)
costPer10 = [NaN; diff(capOff)*1000 ./ (diff(offsetSweep.')*100)];
disp(table(1000*offsetSweep.', capOff, costPer10, ...
     'VariableNames', {'PosicionCarga_mm','CargaUtil_kg','Costo_g_por_10mm'}));

fprintf("=== SENSIBILIDAD A LA MASA DE LA PINZA (carga a %.0f mm) ===\n", 1000*cfg.loadOffset);
capMass = zeros(numel(massSweep),1);
for k = 1:numel(massSweep)
    Sk = S; Sk.mTool = massSweep(k);
    capMass(k) = payload_capacity(a0, Sk, available);
end
disp(table(1000*massSweep.', capMass, ...
     'VariableNames', {'MasaPinza_g','CargaUtil_kg'}));
fprintf("NOTA: los %.0f g son solo el servo; el cuerpo impreso y la tornilleria suman.\n\n", 1000*mTool);

%% 5. Envelope de operacion por junta
%  Techo de aceleracion de la junta j suponiendo que las DEMAS mantienen su
%  aceleracion de diseno (coherente con el modelo acoplado).
accCeil = zeros(1,nJ);
for j = 1:nJ
    lo = 0; hi = 200;
    for it = 1:40
        mid = (lo+hi)/2; aTest = a0; aTest(j) = mid;
        r = torque_worst(cfg.swl, aTest, S);
        if r(j) <= available(j), lo = mid; else, hi = mid; end
    end
    accCeil(j) = lo;
end
limitedBy = strings(nJ,1);
for j = 1:nJ
    if accCeil(j) >= a0(j), limitedBy(j) = "cumple"; else, limitedBy(j) = "NO CUMPLE"; end
end
disp("=== ENVELOPE DE OPERACION por junta (a la SWL declarada) ===");
disp(table((1:nJ).', cfg.jointMaxVel.', a0.', accCeil.', limitedBy, ...
     'VariableNames', {'Junta','VelMax_rads','AcelDiseno','TechoAcel','Estado'}));

%% 6. Servicio de las cajas y limite de corriente que las protege
%  El torque que ve la salida de la caja es el de la junta dividido por la etapa
%  de correa. Ademas se compara el torque DISPONIBLE de la junta contra lo que la
%  caja aguanta: si el motor puede entregar mas que el pico permisible, la caja
%  no esta protegida por el diseno y hay que limitarla por corriente.
idx     = find(~isnan(cfg.gbRatedTorque));
gbOut   = reqSWL(idx) ./ (cfg.belt(idx).*cfg.beltEff(idx));      % torque en la salida de la caja
sfCont  = cfg.gbRatedTorque(idx) ./ gbOut;
jointCap= cfg.gbPeakTorque(idx) .* cfg.belt(idx) .* cfg.beltEff(idx);   % techo de junta que impone la caja
overCap = available(idx) ./ jointCap;                                    % >1 => el motor puede romperla
iLimit  = min(1, 1./overCap);                                            % fraccion del punto de operacion
disp("=== SERVICIO DE CAJAS (a la SWL declarada) ===");
disp(table(cfg.gearboxModel(idx).', gbOut.', cfg.gbRatedTorque(idx).', sfCont.', ...
           cfg.gbPeakTorque(idx).', available(idx).', jointCap.', iLimit.'*100, ...
     'VariableNames', {'Caja','SalidaCaja_Nm','Nominal_Nm','SF_continuo','Pico_Nm', ...
                       'DispJunta_Nm','TechoCaja_Nm','LimCorriente_pct'}));
for k = 1:numel(idx)
    if overCap(k) > 1
        fprintf(['ATENCION J%d (%s): el motor puede entregar %.2f N*m en la junta y la caja\n' ...
                 '  admite %.2f N*m de pico -> la sobrepasa en %.0f%%. En bloqueo o choque el\n' ...
                 '  propio tren rompe su reductor. Limitar la corriente del driver al %.0f%% del\n' ...
                 '  punto de operacion (el torque del paso a paso es ~proporcional a la corriente).\n' ...
                 '  El margen real es PEOR: a baja velocidad el motor entrega mas que su punto de\n' ...
                 '  operacion; contrastar con el torque de holding de la hoja de datos.\n'], ...
                 idx(k), cfg.gearboxModel(idx(k)), available(idx(k)), jointCap(k), ...
                 100*(overCap(k)-1), 100*iLimit(k));
    end
end
fprintf("\n");

%% 7. Backlash -> error en el TCP
%  El brazo de palanca de la junta j sobre el TCP es la norma de la columna j del
%  Jacobiano lineal, asi que el peor error de posicion sale directo del cache.
%  Solo cuenta el backlash que el lazo NO puede ver: donde el encoder absoluto va
%  en la salida de la junta (J2, J3) la caja queda dentro del lazo y su juego es
%  medible y corregible; donde va en el eje del motor (J4) el juego de la caja es
%  invisible para el control y es error real de posicionamiento.
armLen = zeros(1,nJ);
for j = 1:nJ, armLen(j) = max(squeeze(vecnorm(D.Jv(:,j,:),2,1))); end
blRad  = deg2rad(cfg.gbBacklash/60);              % arcmin -> rad
tcpErr = blRad .* armLen * 1000;                  % [mm] peor caso geometrico
comp   = cfg.encoderAtJointOutput;                % true = compensado por el encoder
estado = strings(nJ,1); efect = tcpErr;
for j = 1:nJ
    if isnan(cfg.gbBacklash(j)),  estado(j) = "sin caja";      efect(j) = NaN;
    elseif comp(j),               estado(j) = "compensado";    efect(j) = 0;
    else,                         estado(j) = "NO compensado";
    end
end
disp("=== BACKLASH -> ERROR EN EL TCP (peor caso sobre el workspace) ===");
disp(table((1:nJ).', cfg.gbBacklash.', armLen.', tcpErr.', estado, efect.', ...
     'VariableNames', {'Junta','Backlash_arcmin','BrazoMax_m','ErrorGeom_mm','Encoder','ErrorEfectivo_mm'}));
[eMax, jMax] = max(efect(~isnan(efect) & efect > 0));
jList = find(efect > 0);
fprintf("Error de posicionamiento por backlash: %.2f mm (dominante J%d)\n", ...
        sum(efect,'omitnan'), jList(jMax));
fprintf(['J2 y J3 llevan encoder absoluto en la salida -> su juego (%.1f y %.1f mm\n' ...
         'geometricos) queda dentro del lazo y no entra al presupuesto. J4 lleva el\n' ...
         'encoder en el eje del motor, antes de la PG27, asi que sus 3 grados son\n' ...
         'irrecuperables por control: es la limitacion de exactitud del prototipo.\n' ...
         'OJO: el encoder saca el backlash del error ESTATICO, no de la mecanica.\n' ...
         'Sigue apareciendo como flexibilidad bajo carga externa y como limite de\n' ...
         'ancho de banda al invertir el sentido de giro.\n\n'], tcpErr(2), tcpErr(3));

%% 8. Sensibilidad del dimensionamiento a la zona de operacion
%  Restringir la operacion a la zona diestra NO relaja el requerimiento: la pose
%  critica es local de muñeca (eslabon 5-6 horizontal), y esa existe en todos los
%  radios. Es un resultado de robustez, no una carencia.
Sf = load("datos_fase1.mat", "metodos");   % el path ya la resuelve
manip = Sf.metodos(1).val(:);
zName = strings(numel(zonePercentiles),1); zCap = zeros(numel(zonePercentiles),1); zPct = zeros(numel(zonePercentiles),1);
for k = 1:numel(zonePercentiles)
    sel = manip >= prctile(manip, zonePercentiles(k));
    Sz  = torque_terms(cfg, D, sel);
    zCap(k) = payload_capacity(a0, Sz, available);
    zName(k) = sprintf("Yoshikawa >= pct%d", zonePercentiles(k));
    zPct(k) = 100*nnz(sel)/M;
end
disp("=== SENSIBILIDAD A LA ZONA DE OPERACION ===");
disp(table(zName, zPct, zCap, 100*(zCap/zCap(1)-1), ...
     'VariableNames', {'Zona','PctPoses','CargaUtil_kg','Ganancia_pct'}));

%% 9. Desglose del torque del tren a la SWL
motorReq = reqSWL ./ (cfg.reduction .* cfg.transEff);
disp("=== DESGLOSE del tren a la SWL (junta -> correa -> caja -> motor) ===");
disp(table((1:nJ).', reqSWL.', (reqSWL./(cfg.belt.*cfg.beltEff)).', cfg.gbRatedTorque.', ...
           (motorReq*100).', (cfg.opTorque*100).', (cfg.opTorque./motorReq).', ...
     'VariableNames', {'Junta','ReqJunta_Nm','SalidaCaja_Nm','CajaNominal_Nm','ReqMotor_Ncm','OpMotor_Ncm','MargenMotor'}));

%% 10. Figuras
% --- (a) Carga util vs tiempo de ciclo: el canje que define el perfil ---
figure("Name","Perfiles: carga util vs tiempo de ciclo");
isA = startsWith(pName,"A"); isB = ~isA;
plot(pT(isA), pCap(isA), "o-", "LineWidth",1.4, "MarkerFaceColor","w"); hold on;
plot(pT(isB), pCap(isB), "s-", "LineWidth",1.4, "MarkerFaceColor","w");
for p = 1:nP, text(pT(p), pCap(p), "  "+extractBefore(pName(p),4), "FontSize",8); end
yline(cfg.swl, "k--", "SWL "+string(cfg.swl)+" kg", "LabelHorizontalAlignment","left");
grid on; xlabel("Tiempo de ciclo de la trayectoria de prueba [s]"); ylabel("Carga util [kg]");
legend("A: uniforme","B: solo hombro y codo", "Location","southeast");
hold off;

% --- (b) Presupuesto de voladizo ---
figure("Name","Carga util vs voladizo de la carga");
dGrid = linspace(0, 0.12, 25); capGrid = zeros(size(dGrid));
for k = 1:numel(dGrid)
    [Gk, Pk] = load_terms(dGrid(k), D);
    Sk = S; Sk.Gl = Gk(keep,:); Sk.Pl = Pk(:,:,keep);
    capGrid(k) = payload_capacity(a0, Sk, available);
end
plot(1000*dGrid, capGrid, "-", "LineWidth",1.6); grid on; hold on;
plot(1000*cfg.loadOffset, cap, "ko", "MarkerFaceColor","k", "MarkerSize",5);
text(1000*cfg.loadOffset, cap, sprintf("  diseño: %.0f mm / %.2f kg", 1000*cfg.loadOffset, cap), "FontSize",8);
yline(cfg.swl, "k--", "SWL", "LabelHorizontalAlignment","left");
xlabel("Voladizo del centro de masa de la carga [mm]"); ylabel("Carga util [kg]");
hold off;

% --- (c) Torque requerido vs disponible por junta a la SWL ---
%  Escala LINEAL: J6 queda en cero visualmente y corresponde. Sin herramienta
%  montada el ultimo eslabon es el efector desnudo (20.6 g), su inercia es
%  despreciable y su torque (~1e-4 N*m) no participa del dimensionamiento.
figure("Name","Torque requerido vs disponible");
bar([reqSWL.' available.']); grid on; set(gca,"XTickLabel",cfg.joints);
ylabel("Torque de junta [N*m]"); legend("Requerido (caso crítico)","Disponible","Location","northeast");

% --- (d) Factor de seguridad por junta vs carga ---
% El barrido termina en un multiplo de 0.05 y el eje se fija ahi: si se deja el
% autoescalado, MATLAB estira hasta el siguiente tick redondo (0.626 -> 0.7) y las
% curvas quedan colgando antes del borde.
ldMax = ceil(cap*1.1/0.05)*0.05;
ld = linspace(0, ldMax, 40); SFj = zeros(numel(ld), nJ);
for k = 1:numel(ld), SFj(k,:) = available ./ max(torque_worst(ld(k), a0, S), eps); end
figure("Name","Factor de seguridad de torque vs carga");
plot(ld, SFj, "LineWidth",1.3); grid on; hold on;
yline(1.0, "r-", "FS = 1 (limite)", "LabelHorizontalAlignment","left");
xline(cfg.swl, "k--", "SWL", "LabelHorizontalAlignment","left");
xlim([0 ldMax]); ylim([0 4]);
xlabel("Carga util [kg]"); ylabel("Factor de seguridad de torque [-]");
legend(cfg.joints, "Location","eastoutside"); hold off;

% --- (e) La misma informacion que (d), solo las juntas que mandan ---
% Se omiten J4 (FS entre ~8 en vacio y ~4 al final del barrido) y J6 (FS ~1e4
% sin herramienta montada): con ellas dentro, o el eje se corta como en (d) o
% las cuatro curvas que importan quedan aplastadas. Se anota en la figura.
jj = [1 2 3 5]; col = lines(nJ);           % mismo color por junta que en (d)
figure("Name","Factor de seguridad de torque vs carga (J1, J2, J3 y J5)"); hold on;
for j = jj, plot(ld, SFj(:,j), "LineWidth",1.3, "Color",col(j,:)); end
grid on;
yline(1.0, "r-", "FS = 1 (limite)", "LabelHorizontalAlignment","left");
xline(cfg.swl, "k--", "SWL", "LabelHorizontalAlignment","left");
xlim([0 ldMax]); ylim([0 2.5]);
xlabel("Carga util [kg]"); ylabel("Factor de seguridad de torque [-]");
legend(cfg.joints(jj), "Location","eastoutside");
text(0.02*ldMax, 2.38, sprintf("J4 y J6 fuera de escala (FS de %.1f a %.1f, y > %.0f sin herramienta)", ...
     max(SFj(:,4)), min(SFj(:,4)), SFj(1,6)), "FontSize",8, "Color",[0.35 0.35 0.35]);
hold off;

%% ===================== funciones locales =====================
function [cap, jc, c] = payload_capacity(a, S, available)
%PAYLOAD_CAPACITY  Carga maxima antes de superar el torque disponible.
%  Biseccion por junta: el requerimiento crece de forma monotona con la carga.
    nJ = numel(available); c = zeros(1,nJ);
    for j = 1:nJ
        lo = 0; hi = 3.0;
        r = torque_worst(hi, a, S);
        if r(j) <= available(j), c(j) = hi; continue; end
        for it = 1:30
            mid = (lo+hi)/2; r = torque_worst(mid, a, S);
            if r(j) <= available(j), lo = mid; else, hi = mid; end
        end
        c(j) = lo;
    end
    [cap, jc] = min(c);
end

function d = overhang_budget(a, mRef, S, D, keep, cfg, available)
%OVERHANG_BUDGET  Voladizo maximo del CoM de la carga que aun admite mRef [kg].
    lo = 0; hi = 0.30;
    for it = 1:14
        mid = (lo+hi)/2;
        [Gm, Pm] = load_terms(mid, D);
        Sm = S; Sm.Gl = Gm(keep,:); Sm.Pl = Pm(:,:,keep);
        if payload_capacity(a, Sm, available) >= mRef, lo = mid; else, hi = mid; end
    end
    d = lo;
end

% SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
% SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

% SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
% SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
