function D = dynamics_cache(forceRebuild, srcFile)
%DYNAMICS_CACHE  Dynamic pre-computation over the pose cloud of Phase 1.
%
%   D = DYNAMICS_CACHE()            load the cache (built on first use)
%   D = DYNAMICS_CACHE(true)        force a rebuild
%   D = DYNAMICS_CACHE([], file)    use another cloud (name or full path)
%
%   The default cloud is "datos_fase1.mat" (written by the Spanish Phase 1), the
%   one the Spanish phases, the studies and the Live Scripts use when they call
%   this with no argument. The English phases pass "workspace_data.mat". Each
%   cloud has its own cache file, because the two clouds differ in size.
%
%   WHY IT EXISTS: walking the pose cloud calling gravityTorque, massMatrix and
%   geometricJacobian takes minutes. Phases 2 and 3 need it on every run, so it
%   is computed ONCE and kept under cache/.
%
%   WHAT IT STORES (and what it does not):
%     Only what depends on the URDF and on the "qall" cloud of Phase 1:
%       D.Garm  M x nJ        arm gravity WITHOUT payload [N*m]
%       D.Marm  nJ x nJ x M   arm mass matrix, WITHOUT rotor inertia [kg*m^2]
%       D.Jv    3 x nJ x M    linear part of the Jacobian at the flange [m/rad]
%       D.Jw    3 x nJ x M    angular part of the Jacobian [rad/rad]
%       D.Ree   3 x 3 x M     end effector rotation (to orient the overhang)
%     It stores nothing from arm_config (reduction, rotor inertia, efficiencies),
%     so changing a motor or a gearbox does NOT invalidate the cache. Those terms
%     are added by whichever phase uses them.
%
%   HOW THE PAYLOAD IS APPLIED (point mass at a distance d from the flange, along
%   the tool axis). See load_terms():
%       Jp(d)         = Jv - skew(R_ee*[d;0;0]) * Jw
%       tau_grav(m,d) = Garm + m*g*Jp(3,:)'
%       M(m,d)        = Marm + diag(I_rotor*red^2) + m * Jp'*Jp
%
%   The cache is invalidated only when the URDF or the number of poses changes.
%
%   PATHS: the project root is two levels up from this file (common/ is one level
%   below it). The cache folder and the URDF are built from it, because the cache
%   must be WRITTEN to a fixed place; the pose cloud is READ through the MATLAB path.

    if nargin < 1 || isempty(forceRebuild), forceRebuild = false; end

    rootDir  = fileparts(fileparts(mfilename("fullpath")));
    cacheDir = fullfile(rootDir, "cache");
    urdf     = fullfile(rootDir, "model", "ROS2_URDF", "arm_no_tool.urdf");
    assert(isfile(urdf), "Model not found: %s", urdf);

    % --- Pose cloud from Phase 1 --------------------------------------------
    if nargin < 2 || isempty(srcFile), srcFile = "datos_fase1.mat"; end
    src = char(srcFile);
    if ~isfile(src), src = which(src); end        % bare name: resolve through the path
    assert(~isempty(src) && isfile(src), ...
        "Phase 1 pose cloud not found (%s). Run Phase 1 first.", srcFile);

    % Each phase writes its results NEXT TO ITS SCRIPT, so running Phase 1 from two
    % folders leaves two clouds with the same name on the path. MATLAB would take the
    % first one silently: warn instead of using stale data.
    dup = which(char(srcFile), "-all");
    if numel(dup) > 1
        warning("There are %d copies of %s on the path; using %s.\n  Others: %s\n  Run Phase 1 from a single folder or delete the extra copies.", ...
                numel(dup), srcFile, src, strjoin(string(dup(2:end)), " | "));
    end
    [~, srcName] = fileparts(src);
    cacheFile = fullfile(cacheDir, "dynamics_cache_" + string(srcName) + ".mat");

    S = load(src, "qall"); qall = S.qall;

    urdfInfo = dir(urdf);
    stamp    = struct("nPoses", size(qall,1), "urdfDate", urdfInfo.datenum, "urdfBytes", urdfInfo.bytes);

    % --- Is the cache still valid? ---
    if isfile(cacheFile) && ~forceRebuild
        D = load(cacheFile);
        if isequal(D.stamp, stamp)
            fprintf("Dynamic pre-computation: cache (%d poses).\n", stamp.nPoses);
            return;
        end
        fprintf("Dynamic pre-computation: cache does not match the current URDF/cloud -> rebuilding.\n");
    end

    % --- Build ---
    robot = build_robot();
    nJ = numel(homeConfiguration(robot)); M = size(qall,1);
    Garm = zeros(M,nJ); Marm = zeros(nJ,nJ,M);
    Jv = zeros(3,nJ,M); Jw = zeros(3,nJ,M); Ree = zeros(3,3,M);

    fprintf("Dynamic pre-computation: building over %d poses (this takes a while)...\n", M);
    t0 = tic;
    for i = 1:M
        q = qall(i,:);
        Garm(i,:)   = gravityTorque(robot, q);
        Marm(:,:,i) = massMatrix(robot, q);                  % WITHOUT rotor inertia
        J = geometricJacobian(robot, q, "end_efector");      % 1:3 angular, 4:6 linear
        Jw(:,:,i) = J(1:3,:);  Jv(:,:,i) = J(4:6,:);
        T = getTransform(robot, q, "end_efector");  Ree(:,:,i) = T(1:3,1:3);
    end
    fprintf("Dynamic pre-computation: %.1f s.\n", toc(t0));

    if ~isfolder(cacheDir), mkdir(cacheDir); end
    save(cacheFile, "Garm","Marm","Jv","Jw","Ree","qall","stamp","-v7.3");
    D = load(cacheFile);
end

% SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
% SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
