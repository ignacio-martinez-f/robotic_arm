function D = dynamics_cache(forceRebuild, srcFile)
%DYNAMICS_CACHE  Dynamic pre-computation over the pose cloud of Phase 1.
%
%   D = DYNAMICS_CACHE()            load the cache (built on first use)
%   D = DYNAMICS_CACHE(true)        force a rebuild
%   D = DYNAMICS_CACHE([], file)    use another cloud (name or full path)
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
%   PATHS: every path is resolved from this file's own location, so the English
%   set runs straight from matlab_en/ with no project-wide path setup.

    if nargin < 1 || isempty(forceRebuild), forceRebuild = false; end

    % This helper lives in matlab_en/common/, so the English root is one level up.
    enDir    = fileparts(fileparts(mfilename("fullpath")));
    cacheDir = fullfile(enDir, "cache");
    urdf     = fullfile(enDir, "ROS2_URDF", "arm_no_tool.urdf");

    % --- Pose cloud from Phase 1 --------------------------------------------
    if nargin < 2 || isempty(srcFile), srcFile = fullfile(enDir, "workspace_data.mat"); end
    src = char(srcFile);
    if ~isfile(src)
        found = which(src);                       % allow a bare name too
        if ~isempty(found), src = found; end
    end
    assert(isfile(src), ...
        "Phase 1 pose cloud not found (%s). Run phase1_workspace first.", srcFile);

    [~, srcName] = fileparts(src);
    cacheFile = fullfile(cacheDir, "precalculo_dinamico_" + string(srcName) + ".mat");

    S = load(src, "qall"); qall = S.qall;

    assert(isfile(urdf), "Model not found: %s", urdf);
    urdfInfo = dir(urdf);
    stamp    = struct("nPoses", size(qall,1), "urdfDate", urdfInfo.datenum, ...
                      "urdfBytes", urdfInfo.bytes);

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
