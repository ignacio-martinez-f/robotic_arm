%% Estudio - Bandas de uso (corte R-Z) - manipulabilidad COMBINADA (Jacobiano 6x6)
%  Método de evaluación: Yoshikawa sobre el Jacobiano geométrico COMPLETO 6x6
%  -> mezcla velocidades lineales (m) y angulares (rad). Es el índice clásico,
%  pero su valor absoluto mezcla unidades; sirve para destreza GENERAL
%  (posición + orientación). Comparar con estudio_bandas_uso_lineal.m.
%
%  Corte radial R = sqrt(X^2+Y^2) vs Z. Como J1 gira el brazo alrededor de Z,
%  este corte meridiano revolucionado genera el workspace 3D completo.
%  Representación simplificada: campo interpolado en rejilla, clasificado en 5
%  categorías por quintiles, dibujado como áreas poligonales (contourf) + un
%  contorno único de la sección. Correr setup_proyecto antes (J2 a 90°).

clear; clc; close all;
assert(~isempty(which("build_robot")), "Corre primero 'setup_proyecto'.");
studyDir = fileparts(mfilename("fullpath"));

eeName = "end_efector"; N = 200000; rng(0);
robot = build_robot();

%% Muestreo Monte Carlo -> posición y manipulabilidad COMBINADA (6x6)
pts = zeros(N,3); manip = zeros(N,1);
for k = 1:N
    q = randomConfiguration(robot);
    T = getTransform(robot, q, eeName);
    J = geometricJacobian(robot, q, eeName);
    pts(k,:) = T(1:3,4).';
    manip(k) = sqrt(max(det(J*J.'), 0));        % Yoshikawa 6x6 (combinada)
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
fprintf("[COMBINADA] Umbrales (quintiles): %s\n", mat2str(round(thr,4)));
for i = 1:5
    fprintf("  %-9s : %4.1f%% del corte\n", nombres(i), 100*nnz(cat==i)/nnz(~isnan(cat)));
end

%% Figura: áreas poligonales por categoría + contorno único de la sección
figure("Name","Bandas de uso - manipulabilidad combinada (6x6)");
contourf(Rc, Zc, cat, 0.5:1:5.5, "LineColor", [0.4 0.4 0.4], "LineWidth", 0.4);
hold on;
kb = boundary(R, Z, 0.85);
plot(R(kb), Z(kb), "k", "LineWidth", 1.4);
hold off;
axis equal; grid on;
colormap(parula(5)); clim([0.5 5.5]);
cb = colorbar; cb.Ticks = 1:5; cb.TickLabels = nombres;
cb.Label.String = "Destreza - manipulabilidad combinada";
xlabel("R = raíz(X^2 + Y^2)  [m]"); ylabel("Z  [m]");
title("Bandas de uso (corte radial) - manipulabilidad combinada 6x6");

save(fullfile(studyDir, "datos_bandas_uso_combinada.mat"), "Rc","Zc","field","cat","thr","nombres","-v7.3");
fprintf("Guardado: datos_bandas_uso_combinada.mat\n");

% SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
% SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

% SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
% SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
