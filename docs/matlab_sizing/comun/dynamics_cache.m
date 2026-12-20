function D = dynamics_cache(forceRebuild, srcFile)
%DYNAMICS_CACHE  Precalculo dinamico sobre la nube de poses de la Fase 1.
%
%   D = DYNAMICS_CACHE()            carga el cache (lo construye la primera vez)
%   D = DYNAMICS_CACHE(true)        fuerza reconstruirlo
%   D = DYNAMICS_CACHE([], archivo) usa otra nube (p.ej. la de muestra en ingles)
%
%   Cada nube tiene su propio archivo de cache, porque la version en ingles corre
%   con N reducido (version de muestra) y la de la memoria con N = 100 000.
%
%   POR QUE EXISTE: recorrer las 20 000 poses llamando gravityTorque, massMatrix
%   y geometricJacobian tarda ~5 minutos. Las Fases 2 y 3 lo necesitan en cada
%   corrida, asi que se calcula UNA vez y se guarda en cache/precalculo_dinamico.mat.
%
%   QUE GUARDA (y que NO):
%     Guarda solo lo que depende del URDF y de la nube "qall" de la Fase 1:
%       D.Garm  M x nJ        gravedad del brazo SIN carga [N*m]
%       D.Marm  nJ x nJ x M   matriz de masa del brazo, SIN inercia de rotor [kg*m^2]
%       D.Jv    3 x nJ x M    parte lineal del Jacobiano en la brida [m/rad]
%       D.Jw    3 x nJ x M    parte angular del Jacobiano [rad/rad]
%       D.Ree   3 x 3 x M     rotacion del efector (para orientar el voladizo)
%     NO guarda nada de arm_config (reduccion, inercia de rotor, eficiencias):
%     asi, cambiar un motor o una caja NO invalida el cache. Esos terminos se
%     suman en la fase que los usa.
%
%   COMO SE USA LA CARGA (masa puntual a distancia d de la brida, sobre el eje
%   de la herramienta). Ver load_terms():
%       Jp(d)         = Jv - skew(R_ee*[d;0;0]) * Jw
%       tau_grav(m,d) = Garm + m*g*Jp(3,:)'
%       M(m,d)        = Marm + diag(I_rotor*red^2) + m * Jp'*Jp
%
%   El cache se invalida solo si cambia el URDF o el numero de poses.

    if nargin < 1 || isempty(forceRebuild), forceRebuild = false; end

    % Este helper vive en comun/, asi que la raiz del proyecto esta un nivel
    % arriba. Es la unica ruta que se ARMA a mano, porque hay que ESCRIBIR el
    % cache en un directorio concreto; todo lo que se lee se resuelve por el path.
    projDir  = fileparts(fileparts(mfilename("fullpath")));
    cacheDir = fullfile(projDir, "cache");

    % --- Nube de poses de la Fase 1 -----------------------------------------
    %  Se resuelve por el PATH (setup_proyecto ya lo pobla), no construyendo
    %  rutas: asi no depende de donde vivan las carpetas. Por defecto la nube de
    %  la memoria; se puede pasar otra por nombre o por ruta completa.
    if nargin < 2 || isempty(srcFile), srcFile = "datos_fase1.mat"; end
    src = which(char(srcFile));
    if isempty(src) && isfile(srcFile), src = char(srcFile); end          % ruta completa
    if isempty(src), src = which("workspace_data.mat"); end               % respaldo: muestra EN
    assert(~isempty(src) && isfile(src), ...
        "No se encuentra la nube de la Fase 1 (%s) en el path. Corre setup_proyecto y la Fase 1.", srcFile);

    %  Cada fase escribe sus resultados JUNTO AL SCRIPT, asi que correr la Fase 1
    %  desde mlx/ y desde matlab_es/ deja dos nubes con el mismo nombre en el path.
    %  MATLAB tomaria la primera en silencio: avisar en vez de usar datos viejos.
    dup = which(char(srcFile), '-all');
    if numel(dup) > 1
        warning("Hay %d copias de %s en el path; se usa %s.\n  Otras: %s\n  Corre la Fase 1 desde una sola carpeta o borra las sobrantes.", ...
                numel(dup), srcFile, src, strjoin(string(dup(2:end)), " | "));
    end
    [~, srcName] = fileparts(src);
    cacheFile = fullfile(cacheDir, "precalculo_dinamico_" + string(srcName) + ".mat");

    S = load(src, "qall"); qall = S.qall;

    urdf     = which("arm_no_tool.urdf");        % tambien por el path, no por ruta armada
    urdfInfo = dir(urdf);
    stamp    = struct("nPoses", size(qall,1), "urdfDate", urdfInfo.datenum, "urdfBytes", urdfInfo.bytes);

    % --- Cache valido? ---
    if isfile(cacheFile) && ~forceRebuild
        D = load(cacheFile);
        if isequal(D.stamp, stamp)
            fprintf("Precalculo dinamico: cache (%d poses).\n", stamp.nPoses);
            return;
        end
        fprintf("Precalculo dinamico: el cache no coincide con el URDF/nube actual -> se reconstruye.\n");
    end

    % --- Construccion ---
    robot = build_robot();
    nJ = numel(homeConfiguration(robot)); M = size(qall,1);
    Garm = zeros(M,nJ); Marm = zeros(nJ,nJ,M);
    Jv = zeros(3,nJ,M); Jw = zeros(3,nJ,M); Ree = zeros(3,3,M);

    fprintf("Precalculo dinamico: construyendo sobre %d poses (esto tarda varios minutos)...\n", M);
    t0 = tic;
    for i = 1:M
        q = qall(i,:);
        Garm(i,:)   = gravityTorque(robot, q);
        Marm(:,:,i) = massMatrix(robot, q);                  % SIN inercia de rotor
        J = geometricJacobian(robot, q, "end_efector");      % 1:3 angular, 4:6 lineal
        Jw(:,:,i) = J(1:3,:);  Jv(:,:,i) = J(4:6,:);
        T = getTransform(robot, q, "end_efector");  Ree(:,:,i) = T(1:3,1:3);
    end
    fprintf("Precalculo dinamico: %.1f s.\n", toc(t0));

    if ~isfolder(cacheDir), mkdir(cacheDir); end
    save(cacheFile, "Garm","Marm","Jv","Jw","Ree","qall","stamp","-v7.3");
    D = load(cacheFile);
end

% SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
% SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

% SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
% SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
