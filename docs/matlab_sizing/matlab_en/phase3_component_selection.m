%% PHASE 3 - Component Selection (payload, profiles, gearboxes, tolerances)
%  6-DOF robotic arm (Usach prototype) - Robotics System Toolbox R2025a
%
%  WHAT THIS PHASE DELIVERS  (the decisions that sized the drivetrain)
%    1. PAYLOAD with the real tool, and the SAFETY FACTOR of the critical joint.
%       A single FS (torque) plus its equivalent expressed as a load ratio.
%    2. ACCELERATION PROFILES: what payload, overhang and cycle time each
%       kinematic criterion buys. This is the table that fixes cfg.jointAccel.
%    3. OVERHANG BUDGET: how far the centre of mass of the gripper+object
%       assembly may stick out. It is the most sensitive design variable.
%    4. OPERATING ENVELOPE per joint (velocity and acceleration ceiling).
%    5. GEARBOX service check + the CURRENT LIMIT needed so that the motor
%       itself cannot destroy its own reducer.
%    6. BACKLASH -> position error at the TCP.
%    7. SENSITIVITY of the sizing to the operating region.
%
%  PAYLOAD MODEL (see load_terms.m)
%    The URDF carries no tool, so gripper and object are point masses at a
%    distance from the flange, along the tool axis. Their gravity and inertia
%    enter through the Jacobian translated to the load point rather than by
%    adding mass to the link: that makes the overhang a continuous variable and
%    keeps Phase 3 consistent with Phase 2.
%
%  INERTIA MODEL
%    tau_i = |gravity_i| + sum_j |M_ij| * a_j
%    Uses the FULL mass matrix, not just its diagonal. The torque of the joints
%    at the end of the chain is dictated mostly by what the joints behind them
%    do: 86% of J5's inertial term comes from J2 and J3 accelerating, only 11%
%    from J5 itself. It is CONSERVATIVE: worst pose in the workspace with all six
%    joints accelerating in the most adverse sign, two conditions that never
%    coincide in a real trajectory. Phase 2 computes the realistic case with
%    inverseDynamics along the trajectory; the arm lives between the two.
%
%    It is NOT the static case: gravity is only the first term. But at the SWL it
%    turns out to be ~90% of the total in the joints that matter (J2 94%, J3 92%,
%    J5 89%), because the arm is gravity-limited rather than inertia-limited. The
%    exception is J1: vertical axis, zero gravity torque in every pose, so its
%    requirement is 100% inertial. It also omits VELOCITY terms (Coriolis and
%    centrifugal), so it is not an upper bound in the strict sense; see
%    torque_worst.m.
%
%  INPUTS
%    * arm_config.m     -> drivetrain, acceleration profile, tool and SWL.
%    * dynamics_cache.m -> precompute over the Phase 1 cloud (run Phase 1 first).
%    * URDF             -> link masses/inertias (read-only).
%
%  HOW TO RUN: from the matlab_en folder, Phases 1 and 2 first, then this file.
%  WHAT TO EDIT: the USER PARAMETERS block. Hardware lives in arm_config.m.

clear; clc; close all;
% The English set is self-contained: its helpers live in matlab_en/common/ and
% are put on the path from this file's own location, so it runs straight from
% matlab_en/ without any project-wide setup.
addpath(fullfile(fileparts(mfilename("fullpath")), "common"));

assert(~isempty(which("build_robot")),    "Run 'setup_proyecto' first (adds the project paths).");
assert(~isempty(which("dynamics_cache")), "dynamics_cache.m not found on the path.");

cfg = arm_config();
g   = 9.81;
nJ  = cfg.nJ;

% =======================================================================
%  USER PARAMETERS  -  edit here
% =======================================================================
fsTargets   = [1.10 1.15 1.20 1.30];                  % [-]  target TORQUE safety factors
massSweep   = [0.076 0.100 0.125 0.150 0.200];        % [kg] gripper masses to tabulate
offsetSweep = [0.030 0.040 0.050 0.060 0.080 0.100];  % [m]  payload positions to tabulate

% Acceleration profiles to compare. Family A = uniform, family B = shoulder and
% elbow only (slowing the wrist is not worth it: taking a5 to zero recovers
% 0.03 kg, taking a2 and a3 down recovers 0.22 kg).
accProfiles = { ...
  "A1  all 2.00",                [2 2 2 2 2 2];
  "A2  all 1.50",                [1.5 1.5 1.5 1.5 1.5 1.5];
  "A3  all 1.00",                [1 1 1 1 1 1];
  "A4  all 0.75",                [.75 .75 .75 .75 .75 .75];
  "A5  all 0.50",                [.5 .5 .5 .5 .5 .5];
  "B1  J2,J3 1.50 | rest 2.00",  [2 1.5 1.5 2 2 2];
  "B2  J2,J3 1.00 | rest 2.00",  [2 1 1 2 2 2];
  "B3  J2,J3 0.75 | rest 2.00",  [2 .75 .75 2 2 2];
  "B4  J2,J3 0.50 | rest 2.00",  [2 .5 .5 2 2 2] };

zonePercentiles = [0 25 50 75];   % [%] manipulability percentiles for the region study
poseCloud = "workspace_data.mat"; % Phase 1 cloud for this variant (English = reduced sample)
% =======================================================================
%  CORE  -  nothing to edit below this line
% =======================================================================
available = cfg.availJointTorque;
a0        = cfg.jointAccel;
mTool     = cfg.toolMass;
robot     = build_robot();
ref       = test_trajectory(robot);

D = dynamics_cache([], poseCloud);      % resolved through the path (setup_proyecto)
M = size(D.Garm,1);

F = torque_terms(cfg, D);              % terms over ALL poses

% --- Reduced pose set for the sweeps ---------------------------------------
%  The sweeps evaluate the worst case hundreds of times. Only poses near the
%  maximum can be the argmax, so the top 1% of each joint is kept (unloaded and
%  heavily loaded, with the most demanding profile studied) and the result is
%  VALIDATED against the full set before being used.
[~, tauLo] = torque_worst(0.0, 2*ones(1,nJ), F);
[~, tauHi] = torque_worst(2.0, 2*ones(1,nJ), F);
keep = false(M,1);
for j = 1:nJ
    keep = keep | tauLo(:,j) >= prctile(tauLo(:,j),99) | tauHi(:,j) >= prctile(tauHi(:,j),99);
end
S = torque_terms(cfg, D, keep);
capFull = payload_capacity(a0, F, available);
capSub  = payload_capacity(a0, S, available);
assert(abs(capFull-capSub) < 1e-3, "The reduced pose set does not reproduce the full worst case.");
fprintf("Poses: %d total -> %d critical (%.1f%%). Identical capacity: %.4f kg.\n", ...
        M, nnz(keep), 100*nnz(keep)/M, capFull);

%% 0. Echo: drivetrain, design criterion and URDF masses
disp("=== Drivetrain (from arm_config.m) ===");
disp(table(cfg.joints.', cfg.motorModel.', cfg.gearboxModel.', cfg.reduction.', ...
           available.', cfg.reflInertia.', cfg.jointAccel.', ...
     'VariableNames', {'Joint','Motor','Gearbox','Reduction','AvailJoint_Nm','ReflRotorInertia','DesignAcc'}));
fprintf("Design criterion: acceleration profile = %s rad/s^2\n", mat2str(a0));
fprintf("Tool: %.0f g gripper with CoM at %.0f mm | payload at %.0f mm from the flange\n", ...
        1000*mTool, 1000*cfg.toolCoM, 1000*cfg.loadOffset);
fprintf("Declared SWL: %.2f kg\n\n", cfg.swl);

linkName = strings(numel(robot.Bodies),1); linkMass = zeros(numel(robot.Bodies),1);
for b = 1:numel(robot.Bodies), linkName(b)=string(robot.Bodies{b}.Name); linkMass(b)=robot.Bodies{b}.Mass; end
disp("=== Link masses (READ-ONLY, from the URDF) ===");
disp(table(linkName, linkMass, 'VariableNames', {'Link','Mass_kg'}));

%% 1. Payload capacity and safety factor at the declared SWL
[cap, jCrit, capJoint] = payload_capacity(a0, F, available);
reqSWL   = torque_worst(cfg.swl, a0, F);
fsTorque = min(available./reqSWL);
fsLoad   = cap / cfg.swl;

%  Two levels of reading: the LOAD FS is the arm-level figure (the one declared),
%  the TORQUE FS is the joint-by-joint detail (where the physics lives).
fprintf("=== ARM SAFETY FACTOR (global level) ===\n");
disp(table(cfg.swl, cap, string("J"+jCrit), fsLoad, fsTorque, ...
     'VariableNames', {'Declared_SWL_kg','Capacity_kg','CriticalJoint','FS_load','FS_torque_critical'}));

fprintf("=== SAFETY FACTOR PER JOINT at the %.2f kg SWL (detail level) ===\n", cfg.swl);
disp(table((1:nJ).', reqSWL.', available.', (available./reqSWL).', capJoint.', (capJoint/cfg.swl).', ...
     'VariableNames', {'Joint','Req_Nm','Avail_Nm','FS_torque','MaxLoad_kg','FS_load'}));
tau0 = torque_worst(0, a0, F);
beta = tau0(jCrit) / available(jCrit);
fprintf("At the %.2f kg SWL:  TORQUE FS = %.3f  |  LOAD FS = %.3f\n", cfg.swl, fsTorque, fsLoad);
fprintf(['RELATION between the two (they are NOT the same number):\n' ...
         '   FS_torque = 1 / ( beta + (1-beta)/FS_load ),  beta = tau_no_load/tau_avail = %.3f\n' ...
         '   They coincide only if beta = 0, i.e. if the arm were weightless. The load\n' ...
         '   ratio is ALWAYS more optimistic. Convention of this work: COMPUTE in torque\n' ...
         '   (where the physics lives) and REPORT in load (the language of the SWL).\n'], beta);
fprintf("   Check: 1/(beta+(1-beta)/FS_load) = %.3f  vs  measured FS_torque = %.3f\n\n", ...
        1/(beta + (1-beta)/fsLoad), fsTorque);

%% 2. Working load for each target safety factor
fprintf("=== WORKING LOAD for a target TORQUE safety factor ===\n");
swlT = zeros(numel(fsTargets),1);
for k = 1:numel(fsTargets)
    swlT(k) = payload_capacity(a0, S, available/fsTargets(k));
end
disp(table(fsTargets.', swlT, (cap./swlT), ...
     'VariableNames', {'Target_FS_torque','SWL_kg','Equivalent_FS_load'}));

%% 3. Acceleration profiles: what each kinematic criterion buys
nP = size(accProfiles,1);
pName = strings(nP,1); pCap = zeros(nP,1); pVol = zeros(nP,1);
pT = zeros(nP,1); pLim = strings(nP,1); pVj = zeros(nP,1); pVt = zeros(nP,1); pVm = zeros(nP,1);
for p = 1:nP
    a = accProfiles{p,2};
    pName(p) = accProfiles{p,1};
    pCap(p)  = payload_capacity(a, S, available);
    pVol(p)  = overhang_budget(a, cfg.swl, S, D, keep, available);
    [pT(p), pLim(p), pVj(p), pVt(p), pVm(p)] = traj_time(ref, cfg, a);
end
fprintf("=== ACCELERATION PROFILES (test trajectory: %.3f m path) ===\n", ref.Lpath);
disp(table(pName, pCap, 1000*pVol, pT, pLim, pVj, pVt, pVm, ...
     'VariableNames', {'Profile','Payload_kg','Overhang_mm','CycleTime_s','Limited_by', ...
                       'JointVel_rads','TCPVel_peak','TCPVel_mean'}));
fprintf(['READING: family B dominates family A. Slowing shoulder and elbow barely\n' ...
         'lengthens the cycle (another joint sets the clock) yet buys payload; slowing\n' ...
         'EVERYTHING costs time proportionally. Active profile: %s.\n\n'], mat2str(a0));

%% 4. Overhang and gripper-mass budgets
fprintf("=== SENSITIVITY TO OVERHANG (active profile, %.0f g gripper) ===\n", 1000*mTool);
capOff = zeros(numel(offsetSweep),1);
for k = 1:numel(offsetSweep)
    [Gk, Pk] = load_terms(offsetSweep(k), D);
    Sk = S; Sk.Gl = Gk(keep,:); Sk.Pl = Pk(:,:,keep);
    capOff(k) = payload_capacity(a0, Sk, available);
end
costPer10 = [NaN; diff(capOff)*1000 ./ (diff(offsetSweep.')*100)];
disp(table(1000*offsetSweep.', capOff, costPer10, ...
     'VariableNames', {'PayloadPos_mm','Payload_kg','Cost_g_per_10mm'}));

fprintf("=== SENSITIVITY TO GRIPPER MASS (payload at %.0f mm) ===\n", 1000*cfg.loadOffset);
capMass = zeros(numel(massSweep),1);
for k = 1:numel(massSweep)
    Sk = S; Sk.mTool = massSweep(k);
    capMass(k) = payload_capacity(a0, Sk, available);
end
disp(table(1000*massSweep.', capMass, 'VariableNames', {'GripperMass_g','Payload_kg'}));
fprintf("NOTE: the %.0f g are the servo alone; the printed body and fasteners add to it.\n\n", 1000*mTool);

%% 5. Operating envelope per joint
%  Acceleration ceiling of joint j assuming the OTHERS keep their design
%  acceleration (consistent with the coupled model).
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
status = strings(nJ,1);
for j = 1:nJ
    if accCeil(j) >= a0(j), status(j) = "ok"; else, status(j) = "FAILS"; end
end
disp("=== OPERATING ENVELOPE per joint (at the declared SWL) ===");
disp(table((1:nJ).', cfg.jointMaxVel.', a0.', accCeil.', status, ...
     'VariableNames', {'Joint','MaxVel_rads','DesignAcc','AccCeiling','Status'}));

%% 6. Gearbox service and the current limit that protects them
idx      = find(~isnan(cfg.gbRatedTorque));
gbOut    = reqSWL(idx) ./ (cfg.belt(idx).*cfg.beltEff(idx));
sfCont   = cfg.gbRatedTorque(idx) ./ gbOut;
jointCap = cfg.gbPeakTorque(idx) .* cfg.belt(idx) .* cfg.beltEff(idx);
overCap  = available(idx) ./ jointCap;
iLimit   = min(1, 1./overCap);
disp("=== GEARBOX SERVICE (at the declared SWL) ===");
disp(table(cfg.gearboxModel(idx).', gbOut.', cfg.gbRatedTorque(idx).', sfCont.', ...
           cfg.gbPeakTorque(idx).', available(idx).', jointCap.', iLimit.'*100, ...
     'VariableNames', {'Gearbox','GearboxOut_Nm','Rated_Nm','SF_cont','Peak_Nm', ...
                       'AvailJoint_Nm','GearboxCap_Nm','CurrentLimit_pct'}));
for k = 1:numel(idx)
    if overCap(k) > 1
        fprintf(['WARNING J%d (%s): the motor can deliver %.2f N*m at the joint while the\n' ...
                 '  gearbox admits %.2f N*m peak -> it exceeds it by %.0f%%. On a stall or a\n' ...
                 '  collision the drivetrain destroys its own reducer. Limit the driver current\n' ...
                 '  to %.0f%% of the operating point (stepper torque is ~proportional to current).\n' ...
                 '  The real margin is WORSE: at low speed the motor delivers more than its\n' ...
                 '  operating point; check against the datasheet holding torque.\n'], ...
                 idx(k), cfg.gearboxModel(idx(k)), available(idx(k)), jointCap(k), ...
                 100*(overCap(k)-1), 100*iLimit(k));
    end
end
fprintf("\n");

%% 7. Backlash -> TCP error
%  Only the backlash the loop CANNOT see counts: where the absolute encoder sits
%  on the joint output (J2, J3) the gearbox is inside the loop and its play is
%  measurable and correctable; where it sits on the motor shaft (J4) the gearbox
%  play is invisible to the controller and is a real positioning error.
armLen = zeros(1,nJ);
for j = 1:nJ, armLen(j) = max(squeeze(vecnorm(D.Jv(:,j,:),2,1))); end
blRad  = deg2rad(cfg.gbBacklash/60);
tcpErr = blRad .* armLen * 1000;
comp   = cfg.encoderAtJointOutput;
encSt  = strings(nJ,1); effErr = tcpErr;
for j = 1:nJ
    if isnan(cfg.gbBacklash(j)), encSt(j) = "no gearbox";   effErr(j) = NaN;
    elseif comp(j),              encSt(j) = "compensated";  effErr(j) = 0;
    else,                        encSt(j) = "NOT compensated";
    end
end
disp("=== BACKLASH -> TCP ERROR (worst case over the workspace) ===");
disp(table((1:nJ).', cfg.gbBacklash.', armLen.', tcpErr.', encSt, effErr.', ...
     'VariableNames', {'Joint','Backlash_arcmin','MaxArm_m','GeomError_mm','Encoder','EffectiveError_mm'}));
jList = find(effErr > 0);
[~, jm] = max(effErr(jList));
fprintf("Positioning error from backlash: %.2f mm (dominated by J%d)\n", sum(effErr,'omitnan'), jList(jm));
fprintf(['J2 and J3 carry an absolute encoder on the output -> their play (%.1f and %.1f mm\n' ...
         'geometric) stays inside the loop and does not enter the budget. J4 carries its\n' ...
         'encoder on the motor shaft, before the PG27, so its 3 degrees cannot be recovered\n' ...
         'by control: it is the accuracy limitation of the prototype.\n' ...
         'CAVEAT: the encoder removes backlash from the STATIC error, not from the mechanics.\n' ...
         'It still shows up as compliance under external load and as a control-bandwidth\n' ...
         'limit on direction reversal.\n\n'], tcpErr(2), tcpErr(3));

%% 8. Sensitivity of the sizing to the operating region
%  Restricting operation to the dexterous region does NOT relax the requirement:
%  the critical pose is wrist-local (link 5-6 horizontal), and that exists at
%  every radius. It is a robustness result, not a shortcoming.
Sf = load(poseCloud, "metodos");
manip = Sf.metodos(1).val(:);
zName = strings(numel(zonePercentiles),1); zCap = zeros(numel(zonePercentiles),1); zPct = zeros(numel(zonePercentiles),1);
for k = 1:numel(zonePercentiles)
    sel = manip >= prctile(manip, zonePercentiles(k));
    zCap(k) = payload_capacity(a0, torque_terms(cfg, D, sel), available);
    zName(k) = sprintf("Yoshikawa >= pct%d", zonePercentiles(k));
    zPct(k) = 100*nnz(sel)/M;
end
disp("=== SENSITIVITY TO THE OPERATING REGION ===");
disp(table(zName, zPct, zCap, 100*(zCap/zCap(1)-1), ...
     'VariableNames', {'Region','PctPoses','Payload_kg','Gain_pct'}));

%% 9. Drivetrain torque breakdown at the SWL
motorReq = reqSWL ./ (cfg.reduction .* cfg.transEff);
disp("=== DRIVETRAIN breakdown at the SWL (joint -> belt -> gearbox -> motor) ===");
disp(table((1:nJ).', reqSWL.', (reqSWL./(cfg.belt.*cfg.beltEff)).', cfg.gbRatedTorque.', ...
           (motorReq*100).', (cfg.opTorque*100).', (cfg.opTorque./motorReq).', ...
     'VariableNames', {'Joint','JointReq_Nm','GearboxOut_Nm','GearboxRated_Nm','MotorReq_Ncm','MotorOp_Ncm','MotorMargin'}));

%% 10. Figures
figure("Name","Profiles: payload vs cycle time");
isA = startsWith(pName,"A");
plot(pT(isA), pCap(isA), "o-", "LineWidth",1.4, "MarkerFaceColor","w"); hold on;
plot(pT(~isA), pCap(~isA), "s-", "LineWidth",1.4, "MarkerFaceColor","w");
for p = 1:nP, text(pT(p), pCap(p), "  "+extractBefore(pName(p),4), "FontSize",8); end
yline(cfg.swl, "k--", "SWL "+string(cfg.swl)+" kg", "LabelHorizontalAlignment","left");
grid on; xlabel("Cycle time of the test trajectory [s]"); ylabel("Payload [kg]");
legend("A: uniform","B: shoulder and elbow only", "Location","southeast");
title("What each acceleration criterion buys");
hold off;

figure("Name","Payload vs payload overhang");
dGrid = linspace(0, 0.12, 25); capGrid = zeros(size(dGrid));
for k = 1:numel(dGrid)
    [Gk, Pk] = load_terms(dGrid(k), D);
    Sk = S; Sk.Gl = Gk(keep,:); Sk.Pl = Pk(:,:,keep);
    capGrid(k) = payload_capacity(a0, Sk, available);
end
plot(1000*dGrid, capGrid, "-", "LineWidth",1.6); grid on; hold on;
plot(1000*cfg.loadOffset, cap, "ko", "MarkerFaceColor","k", "MarkerSize",5);
text(1000*cfg.loadOffset, cap, sprintf("  design: %.0f mm / %.2f kg", 1000*cfg.loadOffset, cap), "FontSize",8);
yline(cfg.swl, "k--", "SWL", "LabelHorizontalAlignment","left");
xlabel("Payload centre-of-mass overhang [mm]"); ylabel("Payload [kg]");
title("Overhang is the most expensive design variable");
hold off;

%  LINEAR scale: J6 reads as zero and rightly so. With no tool fitted the last
%  link is the bare end effector (20.6 g), its inertia is negligible and its
%  torque (~1e-4 N*m) plays no part in the sizing.
figure("Name","Required vs available joint torque");
bar([reqSWL.' available.']); grid on; set(gca,"XTickLabel",cfg.joints);
ylabel("Joint torque [N*m]"); legend("Required (critical case)","Available","Location","northeast");
title(sprintf("Joint torque at the %.2f kg SWL", cfg.swl));

% The sweep ends on a multiple of 0.05 and the axis is pinned there: left to
% autoscale, MATLAB stretches to the next round tick (0.626 -> 0.7) and the
% curves dangle short of the edge.
ldMax = ceil(cap*1.1/0.05)*0.05;
ld = linspace(0, ldMax, 40); SFj = zeros(numel(ld), nJ);
for k = 1:numel(ld), SFj(k,:) = available ./ max(torque_worst(ld(k), a0, S), eps); end
figure("Name","Torque safety factor vs payload");
plot(ld, SFj, "LineWidth",1.3); grid on; hold on;
yline(1.0, "r-", "FS = 1 (limit)", "LabelHorizontalAlignment","left");
xline(cfg.swl, "k--", "SWL", "LabelHorizontalAlignment","left");
xlim([0 ldMax]); ylim([0 4]);
xlabel("Payload [kg]"); ylabel("Torque safety factor [-]");
legend(cfg.joints, "Location","eastoutside");
title("Torque safety factor per joint vs payload");
hold off;

% --- (e) Same data as (d), governing joints only ---
% J4 (FS from ~8 unloaded to ~4 at the end of the sweep) and J6 (FS ~1e4 with
% no tool fitted) are left out: with them in, either the axis is clipped as in
% (d) or the four curves that matter get flattened. Noted on the figure.
jj = [1 2 3 5]; col = lines(nJ);           % same colour per joint as in (d)
figure("Name","Torque safety factor vs payload (J1, J2, J3 and J5)"); hold on;
for j = jj, plot(ld, SFj(:,j), "LineWidth",1.3, "Color",col(j,:)); end
grid on;
yline(1.0, "r-", "FS = 1 (limit)", "LabelHorizontalAlignment","left");
xline(cfg.swl, "k--", "SWL", "LabelHorizontalAlignment","left");
xlim([0 ldMax]); ylim([0 2.5]);
xlabel("Payload [kg]"); ylabel("Torque safety factor [-]");
legend(cfg.joints(jj), "Location","eastoutside");
text(0.02*ldMax, 2.38, sprintf("J4 and J6 off scale (FS %.1f to %.1f, and > %.0f with no tool)", ...
     max(SFj(:,4)), min(SFj(:,4)), SFj(1,6)), "FontSize",8, "Color",[0.35 0.35 0.35]);
title("Torque safety factor per joint vs payload (governing joints)");
hold off;

%% ===================== local functions =====================
function [cap, jc, c] = payload_capacity(a, S, available)
%PAYLOAD_CAPACITY  Maximum payload before the available joint torque is exceeded.
%  Bisection per joint: the requirement grows monotonically with the payload.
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

function d = overhang_budget(a, mRef, S, D, keep, available)
%OVERHANG_BUDGET  Largest payload CoM overhang that still carries mRef [kg].
    lo = 0; hi = 0.30;
    for it = 1:14
        mid = (lo+hi)/2;
        [Gm, Pm] = load_terms(mid, D);
        Sm = S; Sm.Gl = Gm(keep,:); Sm.Pl = Pm(:,:,keep);
        if payload_capacity(a, Sm, available) >= mRef, lo = mid; else, hi = mid; end
    end
    d = lo;
end
