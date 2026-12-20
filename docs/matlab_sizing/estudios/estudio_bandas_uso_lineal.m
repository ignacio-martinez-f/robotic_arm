%% Estudio - Bandas de uso (corte R-Z) - manipulabilidad LINEAL (traslacional)
%  Método de evaluación: Yoshikawa sobre solo la parte LINEAL del Jacobiano
%  geométrico (filas 4:6 = velocidad lineal del TCP). No mezcla unidades
%  angulares -> mide la destreza de POSICIONAMIENTO en unidades consistentes
%  (m), más fiel a "qué tan libremente puede moverse el TCP en el espacio".
%  Es el método más representativo para tareas de posición; comparar con
%  estudio_bandas_uso_combinada.m. Nota: NO captura las singularidades de
%  muñeca (pérdida de un GDL rotacional) porque ignora la parte angular.
%
%  Corte radial R = sqrt(X^2+Y^2) vs Z (meridiano que, revolucionado por J1,
%  genera el workspace 3D). Representación simplificada: campo interpolado,
%  clasificado en 5 quintiles, áreas poligonales (contourf) + contorno único.
%  Correr setup_proyecto antes (J2 a 90°).

clear; clc; close all;
assert(~isempty(which("build_robot")), "Corre primero 'setup_proyecto'.");
studyDir = fileparts(mfilename("fullpath"));

eeName = "end_efector"; N = 200000; rng(0);
robot = build_robot();

%% Muestreo Monte Carlo -> posición y manipulabilidad LINEAL (traslacional)
pts = zeros(N,3); manip = zeros(N,1);
for k = 1:N
    q = randomConfiguration(robot);
    T = getTransform(robot, q, eeName);
    J = geometricJacobian(robot, q, eeName);
    Jv = J(4:6,:);                              % parte lineal (traslacional) del Jacobiano
    pts(k,:) = T(1:3,4).';
    manip(k) = sqrt(max(det(Jv*Jv.'), 0));      % Yoshikawa traslacional (unidades m^3)
end
R = hypot(pts(:,1), pts(:,2));   % distancia al eje Z
Z = pts(:,3);                    % altura

%% Campo de manipulabilidad en la rejilla R-Z (media por celda, luego suavizado)
nR = 80; nZ = 80; minCount = 5;
Re = linspace(0, max(R), nR+1);  Rc = (Re(1:end-1)+Re(2:end))/2;
Ze = linspace(min(Z), max(Z), nZ+1);  Zc = (Ze(1:end-1)+Ze(2:end))/2;
[~,~,Rb] = histcounts(R, Re);
[~,~,Zb] = histcounts(Z, Ze);
ok = Rb>0 & Zb>0;
cellMean  = accumarray([Zb(ok) Rb(ok)], manip(ok), [nZ nR], @mean, NaN);
cellCount = accumarray([Zb(ok) Rb(ok)], 1,         [nZ nR], @sum,  0);
[GR, GZ] = meshgrid(Rc, Zc);

% Máscara: solo dentro de la sección alcanzable
shp  = alphaShape(R, Z);
mask = inShape(shp, GR, GZ);

% Interpolar desde celdas fiables -> campo continuo sin huecos, y suavizar
valid = cellCount >= minCount & ~isnan(cellMean);
F = scatteredInterpolant(GR(valid), GZ(valid), cellMean(valid), "natural", "nearest");
field = conv2(F(GR, GZ), ones(3)/9, "same");
field(~mask) = NaN;

%% Clasificar en 5 categorías por quintiles
vals = field(mask & ~isnan(field));
thr  = quantile(vals, [0.2 0.4 0.6 0.8]);
cat  = discretize(field, [-inf thr inf]);

nombres = ["Muy baja","Baja","Media","Alta","Muy alta"];
fprintf("[LINEAL] Umbrales (quintiles): %s\n", mat2str(round(thr,4)));
for i = 1:5
    fprintf("  %-9s : %4.1f%% del corte\n", nombres(i), 100*nnz(cat==i)/nnz(~isnan(cat)));
end

%% Figura: áreas poligonales por categoría + contorno único de la sección
figure("Name","Bandas de uso - manipulabilidad lineal (traslacional)");
contourf(Rc, Zc, cat, 0.5:1:5.5, "LineColor", [0.4 0.4 0.4], "LineWidth", 0.4);
hold on;
kb = boundary(R, Z, 0.85);
plot(R(kb), Z(kb), "k", "LineWidth", 1.4);
hold off;
axis equal; grid on;
colormap(parula(5)); clim([0.5 5.5]);
cb = colorbar; cb.Ticks = 1:5; cb.TickLabels = nombres;
cb.Label.String = "Destreza - manipulabilidad lineal (traslacional)";
xlabel("R = raíz(X^2 + Y^2)  [m]"); ylabel("Z  [m]");
title("Bandas de uso (corte radial) - manipulabilidad lineal (traslacional)");

save(fullfile(studyDir, "datos_bandas_uso_lineal.mat"), "Rc","Zc","field","cat","thr","nombres","-v7.3");
fprintf("Guardado: datos_bandas_uso_lineal.mat\n");

% SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
% SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

% SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
% SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
