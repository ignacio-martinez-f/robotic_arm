%% FASE 1 - Caracterizacion Cinematica y Espacio de Trabajo (multi-metodo)
%  Brazo robotico de 6 GDL (prototipo Usach) - Robotics System Toolbox R2025a
%
%  QUE ENTREGA ESTA FASE
%    * Nube de alcance del TCP -> volumen del espacio de trabajo [m^3] y alcance maximo [m]
%    * Seis medidas de DESTREZA por postura muestreada (manipulabilidad):
%        1. Yoshikawa combinada (6x6)       4. Indice de condicion inverso (isotropia)
%        2. Yoshikawa lineal (traslacion)   5. Valor singular minimo (dist. a singularidad)
%        3. Yoshikawa angular (rotacion)    6. Asada / dinamica (capacidad de acelerar)
%    * Un corte radial R-Z continuo por medida (J1 es axisimetrico, asi que el
%      meridiano revolucionado da el espacio de trabajo 3D)
%    * Estadisticas por medida + un dataset (datos_fase1.mat) cuyo "qall" (cada
%      configuracion articular muestreada) es el INPUT que consumen la Fase 2 y la
%      Fase 3 para hallar el peor caso de torque en todo el espacio de trabajo.
%
%  COMO CORRER:  corre setup_proyecto una vez, luego este archivo.
%  QUE EDITAR:   solo el bloque PARAMETROS DE USUARIO. Las masas, inercias y los
%  limites por defecto viven en el URDF (ROS2_URDF/); para probar otros limites,
%  sobre-escribelos abajo SIN tocar el URDF.

clear; clc; close all;
assert(~isempty(which("build_robot")), "Corre primero 'setup_proyecto' (anade las rutas del proyecto).");
outDir = fileparts(mfilename('fullpath')); if isempty(outDir), outDir = pwd; end

% =======================================================================
%  PARAMETROS DE USUARIO  -  edita aqui
% =======================================================================
N        = 100000;           % numero de muestras Monte-Carlo (mas = mapas mas suaves, mas lento)
rngSeed  = 0;                % semilla aleatoria (fija = nube reproducible)
eeName   = "end_efector";    % cuerpo efector usado para FK / Jacobiano
vizMeasure = "Yoshikawa combinada";   % medida de manipulabilidad que colorea las figuras principales
v_task     = 0.20;           % [m/s] velocidad de tarea EXIGIDA para el volumen operacional.
                             % Define el umbral sigma_min(J_lineal) >= v_task/qd_max, es decir:
                             % "el brazo puede mover el TCP a v_task en CUALQUIER direccion".
                             % Es un minimo garantizado en la peor direccion, NO la velocidad
                             % nominal: la trayectoria de prueba de la Fase 2 promedia 0.31 m/s
                             % porque usa direcciones favorables (anisotropia media 5.4x).

% OVERRIDE de limites articulares para pruebas [grados], una fila por junta [inf sup].
% Pon NaN en una fila para conservar el limite del URDF en esa junta. Esto solo
% cambia el rango de MUESTREO aqui; NO modifica el modelo URDF.
limitOverrideDeg = [ NaN NaN ;    % J1
                     NaN NaN ;    % J2
                     NaN NaN ;    % J3
                     NaN NaN ;    % J4
                     NaN NaN ;    % J5
                     NaN NaN ];   % J6
% =======================================================================
%  NUCLEO  -  no necesitas editar debajo de esta linea
% =======================================================================
rng(rngSeed);

%% 1. Modelo (sin tool) + verificacion visual
figure("Name","Verificacion del modelo");
robot = build_robot(true, "Modelo importado (arrastra para rotar)");
nJ = numel(homeConfiguration(robot));

% Lee los limites del URDF y arma los limites ACTIVOS (URDF salvo override)
jName = strings(nJ,1); limURDF = zeros(nJ,2); k = 0;
for b = 1:numel(robot.Bodies)
    J = robot.Bodies{b}.Joint;
    if J.Type ~= "fixed"
        k = k + 1; jName(k) = string(J.Name); limURDF(k,:) = J.PositionLimits;
    end
end
limActive = limURDF;
ovr = deg2rad(limitOverrideDeg);
for j = 1:nJ
    if all(~isnan(ovr(j,:))), limActive(j,:) = ovr(j,:); end
end
srcLim = repmat("URDF",nJ,1);
srcLim(all(~isnan(limitOverrideDeg),2)) = "override";

% Tablas-eco para que las elecciones se vean en los resultados
disp("=== Configuracion de muestreo ===");
disp(table(N, rngSeed, string(eeName), string(vizMeasure), ...
     'VariableNames', {'Muestras','Semilla','Efector','MedidaViz'}));
disp("=== Limites articulares usados para el muestreo (grados) ===");
disp(table(jName, rad2deg(limURDF(:,1)), rad2deg(limURDF(:,2)), ...
           rad2deg(limActive(:,1)), rad2deg(limActive(:,2)), srcLim, ...
     'VariableNames', {'Junta','URDF_inf','URDF_sup','Activo_inf','Activo_sup','Fuente'}));

%% 2. Muestreo: FK + medidas basadas en el Jacobiano (uniforme dentro de los limites ACTIVOS)
pts = zeros(N,3); qall = zeros(N,nJ);
yoshC = zeros(N,1); yoshL = zeros(N,1); yoshA = zeros(N,1);
minsv = zeros(N,1); invc = zeros(N,1); minsvL = zeros(N,1);
span = (limActive(:,2) - limActive(:,1)).';   lo = limActive(:,1).';
tSim = tic;                                     % inicio del cronometro de muestreo/simulacion
for k = 1:N
    q = lo + rand(1,nJ).*span;                  % muestra uniforme dentro de los limites activos
    T = getTransform(robot, q, eeName);
    J = geometricJacobian(robot, q, eeName);    % filas 1:3 angular, 4:6 lineal
    Jw = J(1:3,:); Jv = J(4:6,:); s = svd(J);
    pts(k,:) = T(1:3,4).'; qall(k,:) = q;
    yoshC(k) = sqrt(max(det(J*J.'),  0));       % Yoshikawa 6x6 (combinada)
    yoshL(k) = sqrt(max(det(Jv*Jv.'),0));       % traslacional
    yoshA(k) = sqrt(max(det(Jw*Jw.'),0));       % rotacional
    minsv(k) = min(s);                          % valor singular minimo
    invc(k)  = min(s)/max(s);                   % indice de condicion inverso [0,1]
    minsvL(k)= min(svd(Jv));                    % sigma_min de la parte LINEAL [m/rad] -> volumen operacional
end
% Asada (dinamica) via built-in (usa la matriz de masa; requiere DataFormat row)
try
    asada = manipulabilityIndex(robot, qall, eeName, IndexType='asada');
catch
    asada = nan(N,1);
end
simTime = toc(tSim);                             % tiempo de muestreo/simulacion [s]

% Sub-estudios: una medida de evaluacion por entrada
metodos = struct('id',{},'nombre',{},'desc',{},'val',{});
metodos(1) = struct('id',"yoshikawa_combinada",'nombre',"Yoshikawa combinada",'desc',"Volumen elipsoide 6x6 (posicion+orientacion, unidades mezcladas)",'val',yoshC);
metodos(2) = struct('id',"yoshikawa_lineal",   'nombre',"Yoshikawa lineal",   'desc',"Destreza traslacional (parte lineal del Jacobiano, m^3)",'val',yoshL);
metodos(3) = struct('id',"yoshikawa_angular",  'nombre',"Yoshikawa angular",  'desc',"Destreza rotacional (parte angular del Jacobiano)",'val',yoshA);
metodos(4) = struct('id',"condicion_inversa",  'nombre',"Condicion inversa",  'desc',"Isotropia sigma_min/sigma_max en [0,1] (1=igual en todo sentido)",'val',invc);
metodos(5) = struct('id',"valor_singular_min", 'nombre',"Valor singular minimo",'desc',"Distancia directa a la singularidad (sigma_min)",'val',minsv);
metodos(6) = struct('id',"asada_dinamica",     'nombre',"Asada (dinamica)",   'desc',"Capacidad de acelerar el TCP (usa la matriz de masa)",'val',asada);
nM = numel(metodos);

%% 3. Volumen y alcance
shp3 = alphaShape(pts(:,1),pts(:,2),pts(:,3));
Vol  = volume(shp3);
r    = vecnorm(pts,2,2); alcance = max(r);

%% 4. Rejilla R-Z comun (corte radial; J1 revoluciona el meridiano -> WS 3D)
R = hypot(pts(:,1),pts(:,2)); Z = pts(:,3);
nR=80; nZ=80; minCount=5;
Re=linspace(0,max(R),nR+1); Rc=(Re(1:end-1)+Re(2:end))/2;
Ze=linspace(min(Z),max(Z),nZ+1); Zc=(Ze(1:end-1)+Ze(2:end))/2;
[~,~,Rb]=histcounts(R,Re); [~,~,Zb]=histcounts(Z,Ze);
okc = Rb>0 & Zb>0;
[GR,GZ]=meshgrid(Rc,Zc);
shp2=alphaShape(R,Z); mask=inShape(shp2,GR,GZ);
kb=boundary(R,Z,0.85);

%% 5. Por sub-estudio: campo R-Z continuo + estadisticas + resumen legible
resumen = string(sprintf("INFORME FASE 1 - resumen por metodo\nN=%d  Volumen=%.4f m^3  Alcance max=%.3f m  Tiempo de muestreo=%.1f s\n", N, Vol, alcance, simTime));
for i = 1:nM
    v  = metodos(i).val;
    cm = accumarray([Zb(okc) Rb(okc)], v(okc), [nZ nR], @mean, NaN);
    cc = accumarray([Zb(okc) Rb(okc)], 1,      [nZ nR], @sum,  0);
    vv = cc>=minCount & ~isnan(cm);
    F  = scatteredInterpolant(GR(vv),GZ(vv),cm(vv),"natural","nearest");
    field = conv2(F(GR,GZ), ones(3)/9, "same"); field(~mask)=NaN;
    metodos(i).field = field;

    vf = v(isfinite(v));
    st.min=min(vf); st.max=max(vf); st.mean=mean(vf); st.median=median(vf); st.std=std(vf);
    pr=prctile(vf,[5 25 75 95]); st.p5=pr(1); st.p25=pr(2); st.p75=pr(3); st.p95=pr(4);
    st.fracSing = 100*mean(vf < 0.05*max(vf));
    st.corrReach = corr(v(isfinite(v)), r(isfinite(v)));
    [~,im]=max(field(:)); [zi,ri]=ind2sub(size(field),im);
    st.Rbest=Rc(ri); st.Zbest=Zc(zi);
    metodos(i).stats = st;

    fmt = "\n== %s ==\n  %s\n" + ...
          "  min=%.4g max=%.4g media=%.4g mediana=%.4g std=%.4g\n" + ...
          "  p5/p25/p75/p95: %.4g / %.4g / %.4g / %.4g\n" + ...
          "  casi-singular(<5%%max)=%.1f%%   corr(alcance)=%.3f\n  zona mas diestra: R=%.2f m, Z=%.2f m\n";
    resumen = resumen + sprintf(fmt, ...
        metodos(i).nombre, metodos(i).desc, st.min,st.max,st.mean,st.median,st.std, ...
        st.p5,st.p25,st.p75,st.p95, st.fracSing, st.corrReach, st.Rbest, st.Zbest);
end
disp(resumen);
fid=fopen(fullfile(outDir,"resumen_fase1.txt"),"w"); fprintf(fid,"%s",resumen); fclose(fid);

%% 6. Figuras principales (coloreadas por la medida seleccionada)
iSel = find(arrayfun(@(m) m.nombre==vizMeasure, metodos), 1); if isempty(iSel), iSel=1; end
vSel = metodos(iSel).val;

figure("Name","Espacio de trabajo - "+metodos(iSel).nombre);
[~,ax] = build_robot(true, "Nube de alcance - "+metodos(iSel).nombre);
hold(ax,"on");
scatter3(ax, pts(:,1),pts(:,2),pts(:,3), 6, vSel, "filled", "MarkerFaceAlpha",0.25);
hold(ax,"off"); cb=colorbar(ax); cb.Label.String = metodos(iSel).nombre;

figure("Name","Proyecciones - "+metodos(iSel).nombre);
subplot(1,2,1); scatter(pts(:,1),pts(:,2),4,vSel,"filled"); axis equal; grid on; xlabel("X [m]"); ylabel("Y [m]"); title("Planta (XY)");
subplot(1,2,2); scatter(pts(:,1),pts(:,3),4,vSel,"filled"); axis equal; grid on; xlabel("X [m]"); ylabel("Z [m]"); title("Alzado (XZ)");

figure("Name","Volumen");
plot(shp3,"FaceAlpha",0.3,"EdgeColor","none"); axis equal; grid on; view(135,25);
xlabel("X [m]"); ylabel("Y [m]"); zlabel("Z [m]"); title(sprintf("Volumen ~ %.3f m^3", Vol));

%% 7. Corte radial R-Z continuo: una figura INDIVIDUAL por metodo, SIN titulo
%  Sin titulo ni nombre de figura (el rotulo se pone en LaTeX). Se imprime en
%  consola que numero de figura corresponde a cada metodo, para identificarlas.
for i = 1:nM
    f = figure;
    contourf(Rc, Zc, metodos(i).field, 14, "LineColor","none");
    hold on; plot(R(kb), Z(kb), "k", "LineWidth", 1); hold off;
    axis equal; grid on; colormap(parula); colorbar;
    xlabel("R [m]"); ylabel("Z [m]");
    fprintf("Figura %d = corte: %s\n", f.Number, metodos(i).nombre);
end

%% 8. VOLUMEN OPERACIONAL (criterio derivado de una especificacion)
%  El volumen ALCANZABLE dice hasta donde llega el brazo; no dice si ahi sirve.
%  El volumen OPERACIONAL agrega una exigencia de capacidad de velocidad:
%
%     para mover el TCP a v_task en la direccion MAS DESFAVORABLE hace falta una
%     velocidad de junta v_task/sigma_min(J_lineal); exigir que eso quepa en la
%     velocidad disponible da        sigma_min(J_lineal) >= v_task / qd_max
%
%  El umbral NO es un percentil de la propia muestra (eso seria circular: si se
%  define la zona como "por encima de la mediana", el 50% sale por construccion).
%  Sale de un requisito declarado, y por eso es defendible.
%
%  Se reporta en DOS SABORES porque la restriccion es de ORIENTACION, no de
%  posicion: en un mismo punto del espacio hay orientaciones que cumplen y otras
%  que no. La diferencia entre ambos es en si misma un resultado.
%     V_any = existe AL MENOS UNA orientacion valida en ese punto
%     V_90  = el 90% de las orientaciones muestreadas ahi cumplen
cfgOp  = arm_config();
qdMax  = min(cfgOp.jointMaxVel);
sigThr = v_task / qdMax;
opOK   = minsvL >= sigThr;

% Rejilla R-Z propia, mas gruesa que la de los mapas: para estimar una FRACCION
% dentro de cada celda hacen falta bastantes muestras por celda.
nRo = 40; nZo = 40;
Reo = linspace(0,max(R),nRo+1); Zeo = linspace(min(Z),max(Z),nZo+1);
dRo = Reo(2)-Reo(1); dZo = Zeo(2)-Zeo(1); Rco = (Reo(1:end-1)+Reo(2:end))/2;
[~,~,Rbo] = histcounts(R,Reo); [~,~,Zbo] = histcounts(Z,Zeo);
oko  = Rbo>0 & Zbo>0;
cntO = accumarray([Zbo(oko) Rbo(oko)], 1, [nZo nRo], @sum, 0);
cgO  = accumarray([Zbo(oko&opOK) Rbo(oko&opOK)], 1, [nZo nRo], @sum, 0);
fracO = cgO ./ max(cntO,1);
celV  = 2*pi*repmat(Rco,nZo,1)*dRo*dZo;        % Pappus: cada celda revolucionada por J1
Vgrid = sum(celV(cntO>=minCount), "all");      % alcanzable por ESTE metodo (calibracion)
Vany  = sum(celV(cntO>=minCount & fracO>=0.05), "all");
V90   = sum(celV(cntO>=minCount & fracO>=0.90), "all");

fprintf("\n=== VOLUMEN OPERACIONAL (v_task = %.2f m/s) ===\n", v_task);
fprintf("  Umbral: sigma_min(J_lineal) >= %.4f m/rad  (qd_max = %.3f rad/s)\n", sigThr, qdMax);
fprintf("  sigma_min lineal: min %.4f | mediana %.4f | max %.4f m/rad\n", ...
        min(minsvL), median(minsvL), max(minsvL));
fprintf("  -> la pose mediana garantiza %.3f m/s en su peor direccion\n", median(minsvL)*qdMax);
fprintf("  Poses que cumplen: %.1f%%\n", 100*mean(opOK));
disp(table([Vgrid; Vany; V90], [100; 100*Vany/Vgrid; 100*V90/Vgrid], ...
     'VariableNames', {'Volumen_m3','Pct_alcanzable'}, ...
     'RowNames', {'Alcanzable (revolucion)','Operacional V_any','Operacional V_90'}));
fprintf("  Calibracion: alcanzable %.4f m^3 por revolucion vs %.4f m^3 por alphaShape.\n", Vgrid, Vol);
fprintf("  La revolucion sobreestima (~%.0f%%) porque cuenta enteras las celdas del borde:\n", 100*(Vgrid/Vol-1));
fprintf("  usar los PORCENTAJES como resultado y el alphaShape como cifra absoluta.\n");

figure("Name","Volumen operacional - fraccion de orientaciones validas");
fo = fracO; fo(cntO<minCount) = NaN;
contourf(Rco, (Zeo(1:end-1)+Zeo(2:end))/2, fo, linspace(0,1,11), "LineColor","none"); %#ok<NASGU>
hold on; plot(R(kb), Z(kb), "k", "LineWidth",1.4); hold off;
axis equal; grid on; clim([0 1]); cb2 = colorbar;
cb2.Label.String = sprintf("Fraccion de orientaciones que alcanzan %.2f m/s", v_task);
xlabel("R = raiz(X^2 + Y^2)  [m]"); ylabel("Z  [m]");

%% 9. Exportar (por sub-estudio + comunes). "qall" alimenta la Fase 2 y la Fase 3.
meta = struct("fecha",datestr(now,"yyyy-mm-dd"),"N",N,"eeName",eeName,"metodoViz",vizMeasure, ...
              "nota","Modelo sin tool; muestreo dentro de los limites activos mostrados arriba");
oper = struct("v_task",v_task,"sigThr",sigThr,"qdMax",qdMax,"Vgrid",Vgrid,"Vany",Vany,"V90",V90, ...
              "pctPoses",100*mean(opOK),"frac",fracO,"Rc",Rco,"Zc",(Zeo(1:end-1)+Zeo(2:end))/2);
resumen = resumen + sprintf(['\n== Volumen operacional ==\n' ...
          '  v_task=%.2f m/s  umbral sigma_min>=%.4f m/rad\n' ...
          '  poses que cumplen=%.1f%%\n' ...
          '  V_any=%.4f m^3 (%.1f%% del alcanzable)  V_90=%.4f m^3 (%.1f%%)\n'], ...
          v_task, sigThr, 100*mean(opOK), Vany, 100*Vany/Vgrid, V90, 100*V90/Vgrid);
save(fullfile(outDir,"datos_fase1.mat"), "pts","qall","metodos","Rc","Zc","Vol","r","limActive","meta","oper","minsvL","-v7.3");
fprintf("\nExportado en %s:\n  datos_fase1.mat (por metodo) y resumen_fase1.txt\n", outDir);

% SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
% SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

% SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
% SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
