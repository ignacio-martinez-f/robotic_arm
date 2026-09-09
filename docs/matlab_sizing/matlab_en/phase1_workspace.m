%% PHASE 1 - Kinematic Characterization and Workspace (multi-method)
%  6-DOF robotic arm (Usach prototype) - Robotics System Toolbox R2025a
%
%  WHAT THIS PHASE DELIVERS
%    * Reach cloud of the TCP -> workspace volume [m^3] and maximum reach [m]
%    * Six DEXTERITY measures evaluated per sampled pose (manipulability):
%        1. Yoshikawa combined (6x6)        4. Inverse condition number (isotropy)
%        2. Yoshikawa linear (translation)  5. Minimum singular value (dist. to singularity)
%        3. Yoshikawa angular (rotation)    6. Asada / dynamic (ability to accelerate)
%    * A continuous R-Z radial cross-section per measure (J1 yaw is axisymmetric,
%      so the meridian revolved gives the 3-D workspace)
%    * Statistics per measure + a saved dataset (workspace_data.mat) whose "qall"
%      (every sampled joint configuration) is the INPUT consumed by Phase 2 and
%      Phase 3 to find the worst-case torque over the whole workspace.
%
%  HOW TO RUN:  open the matlab_en folder in MATLAB and run this file. The folder
%  is self-contained (build_robot.m, arm_config.m and ROS2_URDF/ live here), so no
%  extra setup is needed. Run the phases IN ORDER: Phase 1 first (it writes
%  workspace_data.mat, which Phase 2 and Phase 3 then read), then Phase 2, then 3.
%  WHAT TO EDIT: only the USER PARAMETERS block below. Link masses, inertias and
%  the default joint limits live in the URDF (ROS2_URDF/); to test different
%  limits, override them below WITHOUT touching the URDF.

clear; clc; close all;
% The English set is self-contained: its helpers live in matlab_en/common/ and
% are put on the path from this file's own location, so it runs straight from
% matlab_en/ without any project-wide setup.
addpath(fullfile(fileparts(mfilename("fullpath")), "common"));

assert(~isempty(which("build_robot")), ...
    "build_robot.m not found. Run this from the matlab_en folder (it holds build_robot.m, arm_config.m, common/ and ROS2_URDF/).");
projDir = fileparts(which("build_robot"));

% =======================================================================
%  USER PARAMETERS  -  edit here
% =======================================================================
N        = 3000;             % Monte-Carlo samples. 3000 = quick demo (~5 s). This English
                             % variant is the SAMPLE version; the thesis run lives in
                             % matlab_es and uses N = 100000 (~4 min), which gives a more
                             % conservative worst-case set for Phases 2-3.
rngSeed  = 0;                % random seed (fixed = reproducible cloud)
eeName   = "end_efector";    % end-effector body used for FK / Jacobian
vizMeasure = "Yoshikawa combined";   % manipulability measure that colors the main figures
v_task     = 0.20;           % [m/s] task velocity REQUIRED for the operational volume.
                             % Sets the threshold sigma_min(J_linear) >= v_task/qd_max,
                             % i.e. "the arm can move the TCP at v_task in ANY direction".
                             % It is a guaranteed minimum in the WORST direction, not the
                             % nominal speed: the Phase 2 test trajectory averages 0.31 m/s
                             % because it uses favourable directions (mean anisotropy 5.4x).

% Joint-limit OVERRIDE for what-if tests [deg], one row per joint [lower upper].
% Put NaN in a row to keep that joint's limit from the URDF. This only changes
% the SAMPLING range here; it does NOT modify the URDF model.
limitOverrideDeg = [ NaN NaN ;    % J1
                     NaN NaN ;    % J2
                     NaN NaN ;    % J3
                     NaN NaN ;    % J4
                     NaN NaN ;    % J5
                     NaN NaN ];   % J6
% =======================================================================
%  CORE  -  no need to edit below this line
% =======================================================================
rng(rngSeed);

%% 1. Model (tool-less) + visual check
figure("Name","Model check");
robot = build_robot(true, "Imported model (drag to rotate)");
nJ = numel(homeConfiguration(robot));

% Read the URDF joint limits and build the ACTIVE limits (URDF unless overridden)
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

% Echo tables so the active choices are visible in the results
disp("=== Sampling configuration ===");
disp(table(N, rngSeed, string(eeName), string(vizMeasure), ...
     'VariableNames', {'Samples','Seed','EndEffector','VizMeasure'}));
disp("=== Joint limits used for sampling (deg) ===");
disp(table(jName, rad2deg(limURDF(:,1)), rad2deg(limURDF(:,2)), ...
           rad2deg(limActive(:,1)), rad2deg(limActive(:,2)), srcLim, ...
     'VariableNames', {'Joint','URDF_low','URDF_up','Active_low','Active_up','Source'}));

%% 2. Sampling: FK + Jacobian-based measures (uniform within the ACTIVE limits)
pts = zeros(N,3); qall = zeros(N,nJ);
yoshC = zeros(N,1); yoshL = zeros(N,1); yoshA = zeros(N,1);
minsv = zeros(N,1); invc = zeros(N,1); minsvL = zeros(N,1);
span = (limActive(:,2) - limActive(:,1)).';   lo = limActive(:,1).';
tSim = tic;                                    % start of the sampling/simulation timer
for k = 1:N
    q = lo + rand(1,nJ).*span;                 % uniform draw inside the active limits
    T = getTransform(robot, q, eeName);
    J = geometricJacobian(robot, q, eeName);   % rows 1:3 angular, 4:6 linear
    Jw = J(1:3,:); Jv = J(4:6,:); s = svd(J);
    pts(k,:) = T(1:3,4).'; qall(k,:) = q;
    yoshC(k) = sqrt(max(det(J*J.'),  0));      % Yoshikawa 6x6 (combined)
    yoshL(k) = sqrt(max(det(Jv*Jv.'),0));      % translational
    yoshA(k) = sqrt(max(det(Jw*Jw.'),0));      % rotational
    minsv(k) = min(s);                         % minimum singular value
    invc(k)  = min(s)/max(s);                  % inverse condition number [0,1]
    minsvL(k)= min(svd(Jv));                   % sigma_min of the LINEAR part [m/rad] -> operational volume
end
% Asada (dynamic) manipulability via built-in (uses the mass matrix; needs row format)
try
    asada = manipulabilityIndex(robot, qall, eeName, IndexType='asada');
catch
    asada = nan(N,1);
end
simTime = toc(tSim);                            % sampling/simulation time [s]

% Sub-studies: one evaluation measure per entry
metodos = struct('id',{},'name',{},'desc',{},'val',{});
metodos(1) = struct('id',"yoshikawa_combined",'name',"Yoshikawa combined",'desc',"6x6 ellipsoid volume (position+orientation, mixed units)",'val',yoshC);
metodos(2) = struct('id',"yoshikawa_linear",  'name',"Yoshikawa linear",  'desc',"Translational dexterity (linear part of the Jacobian, m^3)",'val',yoshL);
metodos(3) = struct('id',"yoshikawa_angular", 'name',"Yoshikawa angular", 'desc',"Rotational dexterity (angular part of the Jacobian)",'val',yoshA);
metodos(4) = struct('id',"inverse_condition", 'name',"Inverse condition", 'desc',"Isotropy sigma_min/sigma_max in [0,1] (1 = equal in every direction)",'val',invc);
metodos(5) = struct('id',"min_singular_value",'name',"Min singular value",'desc',"Direct distance to a singularity (sigma_min)",'val',minsv);
metodos(6) = struct('id',"asada_dynamic",     'name',"Asada (dynamic)",   'desc',"Ability to accelerate the TCP (uses the mass matrix)",'val',asada);
nM = numel(metodos);

%% 3. Volume and reach
shp3 = alphaShape(pts(:,1),pts(:,2),pts(:,3));
Vol  = volume(shp3);
r    = vecnorm(pts,2,2); reachMax = max(r);

%% 4. Common R-Z grid (radial cross-section; J1 revolves the meridian -> 3-D WS)
R = hypot(pts(:,1),pts(:,2)); Z = pts(:,3);
nR=80; nZ=80; minCount=5;
Re=linspace(0,max(R),nR+1); Rc=(Re(1:end-1)+Re(2:end))/2;
Ze=linspace(min(Z),max(Z),nZ+1); Zc=(Ze(1:end-1)+Ze(2:end))/2;
[~,~,Rb]=histcounts(R,Re); [~,~,Zb]=histcounts(Z,Ze);
okc = Rb>0 & Zb>0;
[GR,GZ]=meshgrid(Rc,Zc);
shp2=alphaShape(R,Z); mask=inShape(shp2,GR,GZ);
kb=boundary(R,Z,0.85);

%% 5. Per sub-study: continuous R-Z field + statistics + readable summary
summary = string(sprintf("PHASE 1 REPORT - summary per measure\nN=%d  Volume=%.4f m^3  Max reach=%.3f m  Sampling time=%.1f s\n", N, Vol, reachMax, simTime));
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
          "  min=%.4g max=%.4g mean=%.4g median=%.4g std=%.4g\n" + ...
          "  p5/p25/p75/p95: %.4g / %.4g / %.4g / %.4g\n" + ...
          "  near-singular(<5%%max)=%.1f%%   corr(reach)=%.3f\n  most dexterous zone: R=%.2f m, Z=%.2f m\n";
    summary = summary + sprintf(fmt, ...
        metodos(i).name, metodos(i).desc, st.min,st.max,st.mean,st.median,st.std, ...
        st.p5,st.p25,st.p75,st.p95, st.fracSing, st.corrReach, st.Rbest, st.Zbest);
end
disp(summary);
fid=fopen(fullfile(projDir,"phase1_summary.txt"),"w"); fprintf(fid,"%s",summary); fclose(fid);

%% 6. Main figures (colored by the selected measure)
iSel = find(arrayfun(@(m) m.name==vizMeasure, metodos), 1); if isempty(iSel), iSel=1; end
vSel = metodos(iSel).val;

figure("Name","Workspace - "+metodos(iSel).name);
[~,ax] = build_robot(true, "Reach cloud - "+metodos(iSel).name);
hold(ax,"on");
scatter3(ax, pts(:,1),pts(:,2),pts(:,3), 6, vSel, "filled", "MarkerFaceAlpha",0.25);
hold(ax,"off"); cb=colorbar(ax); cb.Label.String = metodos(iSel).name;

figure("Name","Projections - "+metodos(iSel).name);
subplot(1,2,1); scatter(pts(:,1),pts(:,2),4,vSel,"filled"); axis equal; grid on; xlabel("X [m]"); ylabel("Y [m]"); title("Top view (XY)");
subplot(1,2,2); scatter(pts(:,1),pts(:,3),4,vSel,"filled"); axis equal; grid on; xlabel("X [m]"); ylabel("Z [m]"); title("Side view (XZ)");

figure("Name","Volume");
plot(shp3,"FaceAlpha",0.3,"EdgeColor","none"); axis equal; grid on; view(135,25);
xlabel("X [m]"); ylabel("Y [m]"); zlabel("Z [m]"); title(sprintf("Volume ~ %.3f m^3", Vol));

%% 7. Radial R-Z cross-section: ALL measures in a single image (tiled)
%  The EN/run version groups every measure in one titled figure for a compact
%  overview. The thesis ES version (fase1_espacio_trabajo.m) keeps them as
%  independent, untitled figures so each caption goes in LaTeX.
figure("Name","R-Z cross-sections (all measures)","Position",[60 60 1200 720]);
ncCS = ceil(nM/2);
for i = 1:nM
    subplot(2, ncCS, i);
    contourf(Rc, Zc, metodos(i).field, 14, "LineColor","none");
    hold on; plot(R(kb), Z(kb), "k", "LineWidth", 1); hold off;
    axis equal; grid on; colormap(parula); colorbar;
    xlabel("R [m]"); ylabel("Z [m]"); title(metodos(i).name);
end
sgtitle("R-Z cross-sections by manipulability measure");

%% 8. OPERATIONAL VOLUME (criterion derived from a specification)
%  The reachable volume says how far the arm gets, not whether it is useful
%  there. The OPERATIONAL volume adds a velocity-capability requirement:
%
%     moving the TCP at v_task in the MOST ADVERSE direction needs a joint speed
%     of v_task/sigma_min(J_linear); requiring that to fit inside the available
%     joint speed gives      sigma_min(J_linear) >= v_task / qd_max
%
%  The threshold is NOT a percentile of the sample itself (that would be
%  circular: define the region as "above the median" and 50% comes out by
%  construction). It comes from a declared requirement, which is why it is
%  defensible.
%
%  Reported in TWO FLAVOURS because the constraint is one of ORIENTATION, not
%  position: at the same point some orientations qualify and others do not. The
%  gap between them is itself a result.
%     V_any = at least ONE valid orientation exists at that point
%     V_90  = 90% of the sampled orientations there qualify
%
%  SAMPLE-SIZE CAVEAT: the per-cell fractions need many samples per cell. At the
%  demo N of this English variant most cells fall below minCount and drop out, so
%  the absolute volumes here are indicative only. The thesis run (matlab_es,
%  N = 100000) is the one to quote.
cfgOp  = arm_config();
qdMax  = min(cfgOp.jointMaxVel);
sigThr = v_task / qdMax;
opOK   = minsvL >= sigThr;

% Own R-Z grid, coarser than the maps: estimating a FRACTION inside each cell
% needs a decent number of samples per cell.
nRo = 40; nZo = 40;
Reo = linspace(0,max(R),nRo+1); Zeo = linspace(min(Z),max(Z),nZo+1);
dRo = Reo(2)-Reo(1); dZo = Zeo(2)-Zeo(1); Rco = (Reo(1:end-1)+Reo(2:end))/2;
Zco = (Zeo(1:end-1)+Zeo(2:end))/2;
[~,~,Rbo] = histcounts(R,Reo); [~,~,Zbo] = histcounts(Z,Zeo);
oko  = Rbo>0 & Zbo>0;
cntO = accumarray([Zbo(oko) Rbo(oko)], 1, [nZo nRo], @sum, 0);
cgO  = accumarray([Zbo(oko&opOK) Rbo(oko&opOK)], 1, [nZo nRo], @sum, 0);
fracO = cgO ./ max(cntO,1);
celV  = 2*pi*repmat(Rco,nZo,1)*dRo*dZo;        % Pappus: each cell revolved by J1
Vgrid = sum(celV(cntO>=minCount), "all");
Vany  = sum(celV(cntO>=minCount & fracO>=0.05), "all");
V90   = sum(celV(cntO>=minCount & fracO>=0.90), "all");

fprintf("\n=== OPERATIONAL VOLUME (v_task = %.2f m/s) ===\n", v_task);
fprintf("  Threshold: sigma_min(J_linear) >= %.4f m/rad  (qd_max = %.3f rad/s)\n", sigThr, qdMax);
fprintf("  linear sigma_min: min %.4f | median %.4f | max %.4f m/rad\n", ...
        min(minsvL), median(minsvL), max(minsvL));
fprintf("  -> the median pose guarantees %.3f m/s in its worst direction\n", median(minsvL)*qdMax);
fprintf("  Poses that qualify: %.1f%%\n", 100*mean(opOK));
disp(table([Vgrid; Vany; V90], [100; 100*Vany/Vgrid; 100*V90/Vgrid], ...
     'VariableNames', {'Volume_m3','Pct_reachable'}, ...
     'RowNames', {'Reachable (revolution)','Operational V_any','Operational V_90'}));
fprintf("  Calibration: reachable %.4f m^3 by revolution vs %.4f m^3 by alphaShape.\n", Vgrid, Vol);
fprintf("  Revolution overestimates (~%.0f%%) because it counts border cells whole:\n", 100*(Vgrid/Vol-1));
fprintf("  use the PERCENTAGES as the result and alphaShape as the absolute figure.\n");

figure("Name","Operational volume - fraction of valid orientations");
fo = fracO; fo(cntO<minCount) = NaN;
contourf(Rco, Zco, fo, linspace(0,1,11), "LineColor","none");
hold on; plot(R(kb), Z(kb), "k", "LineWidth",1.4); hold off;
axis equal; grid on; clim([0 1]); cb2 = colorbar;
cb2.Label.String = sprintf("Fraction of orientations reaching %.2f m/s", v_task);
xlabel("R = sqrt(X^2 + Y^2)  [m]"); ylabel("Z  [m]");
title(sprintf("Operational volume at v_{task} = %.2f m/s", v_task));

%% 9. Export (per sub-study + common). "qall" feeds Phase 2 and Phase 3.
meta = struct("date",datestr(now,"yyyy-mm-dd"),"N",N,"eeName",eeName,"vizMeasure",vizMeasure, ...
              "note","Tool-less model; sampling within the active joint limits shown above");
oper = struct("v_task",v_task,"sigThr",sigThr,"qdMax",qdMax,"Vgrid",Vgrid,"Vany",Vany,"V90",V90, ...
              "pctPoses",100*mean(opOK),"frac",fracO,"Rc",Rco,"Zc",Zco);
summary = summary + sprintf(['\n== Operational volume ==\n' ...
          '  v_task=%.2f m/s  threshold sigma_min>=%.4f m/rad\n' ...
          '  poses that qualify=%.1f%%\n' ...
          '  V_any=%.4f m^3 (%.1f%% of reachable)  V_90=%.4f m^3 (%.1f%%)\n'], ...
          v_task, sigThr, 100*mean(opOK), Vany, 100*Vany/Vgrid, V90, 100*V90/Vgrid);
save(fullfile(projDir,"workspace_data.mat"), "pts","qall","metodos","Rc","Zc","Vol","r","limActive","meta","oper","minsvL","-v7.3");
fprintf("\nExported: workspace_data.mat (per measure) and phase1_summary.txt\n");
