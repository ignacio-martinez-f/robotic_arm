%% PHASE 2 - Dynamic Analysis and Motion Profiles
%  6-DOF robotic arm (Usach prototype) - Robotics System Toolbox R2025a
%
%  WHAT THIS PHASE DELIVERS
%    * CYCLE TIME of a test move that respects both the VELOCITY limit and the
%      design ACCELERATION profile at the same time.
%    * JOINT TORQUE along the trajectory (the REALISTIC case: full
%      inverseDynamics, with coupling, Coriolis and the overhung payload).
%    * The SIZING BAND: realistic trajectory vs the worst-case envelope of
%      Phase 3. The arm lives between the two.
%    * Trapezoidal vs S-curve (min-jerk) profile comparison on all 6 joints.
%
%  WHY THE TIME IS NOT CHOSEN BUT DERIVED
%    With the waypoints fixed, the only free parameter is the total time T, and
%    scaling it moves velocity as 1/T but acceleration as 1/T^2: they are not
%    independent. Sizing T from the velocity limit alone would let the
%    acceleration peak land anywhere, and Phase 3 sizes the motors for a given
%    acceleration profile. Both conditions are imposed together (see
%    traj_time.m) so that the two phases describe the same arm.
%
%  PAYLOAD
%    Gripper and object hang from the model as rigid bodies at their real
%    position (attach_payload.m). externalForce is NOT used: it only represents
%    weight and would lose the inertia of the overhung payload during
%    acceleration. Verified to match the Phase 3 Jacobian model to 1e-15.
%
%  INPUTS
%    * arm_config.m     -> drivetrain, acceleration profile, tool and SWL.
%    * dynamics_cache.m -> for the worst-case envelope (run Phase 1 first).
%    * URDF             -> link masses and inertias (read-only here).
%
%  HOW TO RUN: from the matlab_en folder, Phase 1 first, then this file.
%  WHAT TO EDIT: the USER PARAMETERS block. Hardware lives in arm_config.m.

clear; clc; close all;
% The English set is self-contained: its helpers live in matlab_en/common/ and
% are put on the path from this file's own location, so it runs straight from
% matlab_en/ without any project-wide setup.
addpath(fullfile(fileparts(mfilename("fullpath")), "common"));

assert(~isempty(which("build_robot")), "Run 'setup_proyecto' first (adds the project paths).");

cfg = arm_config();
g   = 9.81;
nJ  = cfg.nJ;

% =======================================================================
%  USER PARAMETERS  -  edit here
% =======================================================================
payload_kg = cfg.swl;       % [kg] payload for this run (defaults to the declared SWL)

% Trajectory visualisation (Section 1b / 1c)
showArmPoses      = 0;      % 0 = one arm + coloured path (cleaner). 1-3 = extra static poses
posePercent       = 0.30;   % [0..1] fraction of the path where the GREY arm is drawn (Section 1c)
animateTrajectory = true;   % true = live animation of the arm along the path
exportGif         = true;   % true = also save an animated GIF next to this .m
gifSpeed          = 1.0;    % [-]  1.0 = real time; 1.5, 2 = faster for presentations
gifSize           = [1920 1080];% [W H] px GIF frame (uniform scale, centred, no cropping)

poseCloud = "workspace_data.mat";  % Phase 1 cloud for this variant (English = reduced sample)
% =======================================================================
%  CORE  -  nothing to edit below this line
% =======================================================================
robot  = build_robot();
q0     = homeConfiguration(robot);

% Loaded model: fixed gripper + payload, both as overhung rigid bodies
robotL = attach_payload(robot,  cfg.toolMass, cfg.toolCoM,    "tool");
robotL = attach_payload(robotL, payload_kg,   cfg.loadOffset, "payload");

available = cfg.availJointTorque;
a0        = cfg.jointAccel;

%% 0. Echo: drivetrain, criterion and URDF masses
disp("=== Transmission and active motors (from arm_config.m) ===");
disp(table(cfg.joints.', cfg.motorModel.', cfg.gearbox.', cfg.belt.', cfg.reduction.', ...
           (cfg.opTorque*100).', cfg.opRPM.', cfg.transEff.', available.', cfg.jointMaxVel_rpm.', a0.', ...
     'VariableNames', {'Joint','Motor','Gearbox','Belt','Reduction','OpTorque_Ncm','OpRPM', ...
                       'Eff','AvailJoint_Nm','JointVel_rpm','DesignAcc'}));
fprintf("Payload for this run: %.2f kg at %.0f mm | gripper %.0f g at %.0f mm\n\n", ...
        payload_kg, 1000*cfg.loadOffset, 1000*cfg.toolMass, 1000*cfg.toolCoM);

linkName = strings(numel(robot.Bodies),1); linkMass = zeros(numel(robot.Bodies),1);
for b = 1:numel(robot.Bodies), linkName(b)=string(robot.Bodies{b}.Name); linkMass(b)=robot.Bodies{b}.Mass; end
disp("=== Link masses (READ-ONLY, from the URDF; edit in ROS2_URDF/) ===");
disp(table(linkName, linkMass, 'VariableNames', {'Link','Mass_kg'}));

%% 1. Test trajectory: the time is DERIVED from velocity AND acceleration
ref = test_trajectory(robot);
[Ttot, limitedBy, vjPk, vtPk, vtMean] = traj_time(ref, cfg);
nWp  = size(ref.wpts,2); nSeg = nWp - 1;
tpts = linspace(0, Ttot, nWp); tvec = linspace(0, Ttot, ref.Ns);

[qT, qdT, qddT]        = trapveltraj(ref.wpts, ref.Ns, "EndTime", Ttot/nSeg);
[qM, qdM, qddM, qdddM] = minjerkpolytraj(ref.wpts, tpts, ref.Ns);

fprintf("=== KINEMATICS of the test trajectory (%.3f m path) ===\n", ref.Lpath);
fprintf("Cycle time: %.2f s  (limited by %s)\n", Ttot, limitedBy);
disp(table(vjPk, vtPk, vtMean, ...
     'VariableNames', {'PeakJointVel_rads','PeakTCPVel_ms','MeanTCPVel_ms'}));

% The trapezoidal profile peaks differently from min-jerk at the same Ttot:
% check that it does not break the acceleration criterion either.
apkT = max(abs(qddT),[],2).'; apkM = max(abs(qddM),[],2).';
disp("=== Peak acceleration per joint vs the design profile [rad/s^2] ===");
disp(table((1:nJ).', a0.', apkM.', apkT.', (apkM<=a0*1.001).', (apkT<=a0*1.001).', ...
     'VariableNames', {'Joint','DesignAcc','Peak_Scurve','Peak_Trapez','OK_Scurve','OK_Trapez'}));

% Trajectory VALIDITY against the URDF limits (waypoints AND overshoot)
limURDF = zeros(nJ,2); kk = 0;
for b = 1:numel(robot.Bodies)
    Jt = robot.Bodies{b}.Joint;
    if Jt.Type ~= "fixed", kk = kk + 1; limURDF(kk,:) = Jt.PositionLimits; end
end
qTrajMin = min([qM qT],[],2); qTrajMax = max([qM qT],[],2);
exceeds  = (qTrajMin < limURDF(:,1)) | (qTrajMax > limURDF(:,2));
disp("=== Trajectory validity vs joint limits [deg] (Exceeds=1 -> out of range) ===");
disp(table((1:nJ).', rad2deg(limURDF(:,1)), rad2deg(limURDF(:,2)), rad2deg(qTrajMin), rad2deg(qTrajMax), exceeds, ...
     'VariableNames', {'Joint','Lim_low','Lim_high','Traj_min','Traj_max','Exceeds'}));
if any(exceeds)
    warning("The trajectory exceeds joint limits on %s -> those poses and torques are NOT physically valid.", ...
            strjoin("J"+string(find(exceeds).'), ", "));
end

%% 1b. Trajectory in the workspace, coloured by manipulability (combined Yoshikawa)
pTraj = zeros(3,ref.Ns); manipTraj = zeros(1,ref.Ns);
for k = 1:ref.Ns
    qk = qM(:,k).';
    T  = getTransform(robot, qk, "end_efector"); pTraj(:,k) = T(1:3,4);
    Jk = geometricJacobian(robot, qk, "end_efector");
    manipTraj(k) = sqrt(max(det(Jk*Jk.'),0));
end
figure("Name","Trajectory coloured by manipulability");
axT = show(robot, q0, "Frames","off", "PreservePlot", false);
hold(axT,"on");
plot3(axT, pTraj(1,:),pTraj(2,:),pTraj(3,:), "-", "Color",[0.3 0.3 0.3], "LineWidth",1.5);
scatter3(axT, pTraj(1,:),pTraj(2,:),pTraj(3,:), 40, manipTraj, "filled");
axis(axT,"equal"); grid(axT,"on"); view(axT,135,18);
xlabel(axT,"X [m]"); ylabel(axT,"Y [m]"); zlabel(axT,"Z [m]");
cb = colorbar(axT); cb.Label.String = "Yoshikawa manipulability";
title(axT,"Test trajectory over the workspace");
% Reserve margins so the axis labels are never clipped (adjust the AXIS, not the
% window -> does not reintroduce the axis-equal zoom on window resize).
drawnow;
ti = axT.TightInset;
L = max(ti(1)+0.02, 0.18); B = max(ti(2)+0.02, 0.16); T = max(ti(4)+0.02, 0.08); R = 0.22;
axT.Position = [L, B, 1-L-R, 1-B-T];
if showArmPoses > 0
    for k = round(linspace(1, ref.Ns, showArmPoses))
        show(robot, qM(:,k).', "Parent", axT, "PreservePlot", true, "Frames", "off");
    end
end
if animateTrajectory || exportGif
    gifFile = fullfile(fileparts(mfilename("fullpath")), "phase2_trajectory.gif");
    gifStep = 4;
    gifDelay = (gifStep*Ttot/(ref.Ns-1)) / gifSpeed;   % real-time delay, scaled
    for idx = 1:gifStep:ref.Ns
        show(robot, qM(:,idx).', "Parent", axT, "PreservePlot", false, "FastUpdate", true, "Frames", "off");
        drawnow limitrate;
        if exportGif
            % Letterbox onto an exact gifSize canvas: uniform scale, centred.
            % NOTE: imresize(im,sc) rounds the target size UP, so for some frame
            % sizes it returned 1 px more than the canvas, r0/c0 dropped to -1
            % and the assignment indexed at 0. Pin the target size by hand and
            % clamp it to the canvas -> r0,c0 >= 0 always.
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
    if exportGif, fprintf("GIF saved (%.2fx, ~%.1fs, %dx%d px): %s\n", gifSpeed, Ttot/gifSpeed, gifSize(1), gifSize(2), gifFile); end
end
hold(axT,"off");

%% 1c. Presentation figure: traced path + a single GREY arm at posePercent
kPose = min(ref.Ns, max(1, round(posePercent*(ref.Ns-1)) + 1));
figure;
axP = show(robot, qM(:,kPose).', "Frames","off", "Collisions","off", "Visuals","on");
set(findobj(axP,"Type","patch"), "FaceColor",[0.72 0.72 0.72], "EdgeColor","none");
hold(axP,"on");
plot3(axP, pTraj(1,:),pTraj(2,:),pTraj(3,:), "-", "Color",[0.85 0.2 0.2], "LineWidth",1.8);
% Waypoints that define the path (home -> A -> B -> home). Marked with the exact
% FK of qA and qB, not with the nearest sample of the discretised path.
% OPEN circles drawn BEFORE the pose marker: at 30% of the path the TCP sits only
% 22 mm from A, so a filled marker would hide it. With an open circle the red
% pose dot falls inside it and both remain readable.
pA = tform2trvec(getTransform(robot, ref.qA, "end_efector"));
pB = tform2trvec(getTransform(robot, ref.qB, "end_efector"));
plot3(axP, [pA(1) pB(1)], [pA(2) pB(2)], [pA(3) pB(3)], "o", ...
      "MarkerEdgeColor","k", "MarkerFaceColor","none", "MarkerSize",11, "LineWidth",1.3);
scatter3(axP, pTraj(1,kPose),pTraj(2,kPose),pTraj(3,kPose), 50, [0.85 0.2 0.2], "filled");
% "A" goes to the bottom-right of the circle (left + top alignment): at 30% of
% the path the grey arm passes right there and a centre-right label lands on it.
text(axP, pA(1),pA(2),pA(3), "  A", "FontWeight","bold", "FontSize",10, ...
     "HorizontalAlignment","left", "VerticalAlignment","top");
text(axP, pB(1),pB(2),pB(3), "   B", "FontWeight","bold", "FontSize",10);
grid(axP,"on"); view(axP,135,18);
xlabel(axP,"X [m]"); ylabel(axP,"Y [m]"); zlabel(axP,"Z [m]");
title(axP, sprintf("Arm at %.0f%% of the path", 100*posePercent));
% show() sets manual limits around the arm; rescale to ALL the content
axis(axP,"auto"); axis(axP,"equal");
hold(axP,"off");

%% 2. Inverse dynamics along each profile (payload attached to the model)
tauT = zeros(nJ, ref.Ns); tauM = zeros(nJ, ref.Ns);
for k = 1:ref.Ns
    tauM(:,k) = inverseDynamics(robotL, qM(:,k).', qdM(:,k).', qddM(:,k).').';
    tauT(:,k) = inverseDynamics(robotL, qT(:,k).', qdT(:,k).', qddT(:,k).').';
end
reqTraj = max(abs(tauM), [], 2).';

%% 3. THE BAND: realistic trajectory vs worst-case envelope (Phase 3)
D    = dynamics_cache([], poseCloud);   % resuelto por el path (setup_proyecto)
Senv = torque_terms(cfg, D);
reqEnv = torque_worst(payload_kg, a0, Senv);
disp("=== SIZING BAND [N*m] ===");
disp(table((1:nJ).', reqTraj.', reqEnv.', available.', (available./reqTraj).', (available./reqEnv).', ...
           (100*reqTraj./reqEnv).', ...
     'VariableNames', {'Joint','Trajectory','Envelope','Available','FS_traj','FS_env','Traj_pct_Env'}));
fprintf(['READING: "Trajectory" is the realistic case (this particular trajectory, with\n' ...
         'real coupling and Coriolis). "Envelope" is the conservative bound from Phase 3\n' ...
         '(worst pose in the workspace with all six joints accelerating in the worst\n' ...
         'sign). The design is anchored to the envelope: if the arm passes there, it\n' ...
         'passes any trajectory. The test trajectory uses %.0f%% of that bound at its\n' ...
         'critical joint.\n\n'], max(100*reqTraj./reqEnv));

%% 4. Figure: trapezoidal vs S-curve (all 6 joints, one image)
figure("Name","Profiles: trapezoidal vs S-curve","Position",[80 40 950 1100]);
for j = 1:nJ
    bottom = (j == nJ);
    vlo=min([qdT(j,:) qdM(j,:)]);   vhi=max([qdT(j,:) qdM(j,:)]);   vp=0.08*max(vhi-vlo,eps);
    alo=min([qddT(j,:) qddM(j,:)]); ahi=max([qddT(j,:) qddM(j,:)]); ap=0.08*max(ahi-alo,eps);
    jlo=min(qdddM(j,:));            jhi=max(qdddM(j,:));            jp=0.08*max(jhi-jlo,eps);
    subplot(nJ,3,(j-1)*3+1);
      plot(tvec,qdT(j,:),"-",tvec,qdM(j,:),"--","LineWidth",1.1); grid on; ylabel(sprintf("J%d [rad/s]",j));
      xlim([0 Ttot]); ylim([vlo-vp vhi+vp]);
      if j==1, legend("Trapez.","S-curve","Location","best"); title("Velocity"); end
      if bottom, xlabel("t [s]"); end
    subplot(nJ,3,(j-1)*3+2);
      plot(tvec,qddT(j,:),"-",tvec,qddM(j,:),"--","LineWidth",1.1); grid on; ylabel(sprintf("J%d [rad/s^2]",j));
      xlim([0 Ttot]); ylim([alo-ap ahi+ap]);
      if j==1, title("Acceleration"); end
      if bottom, xlabel("t [s]"); end
    subplot(nJ,3,(j-1)*3+3);
      plot(tvec,qdddM(j,:),"--","LineWidth",1.1); grid on; ylabel(sprintf("J%d [rad/s^3]",j));
      xlim([0 Ttot]); ylim([jlo-jp jhi+jp]);
      if j==1, title("Jerk (S-curve)"); end
      if bottom, xlabel("t [s]"); end
end

%% 5. Figure: SIGNED torque along the trajectory
%  Signed rather than magnitude: the sign tells which way each joint pushes and
%  exposes the zero crossings, i.e. the direction reversals, which is where
%  backlash and dry friction show up. In |tau| those crossings look like bounces
%  off the axis and the information is lost.
%  No available-torque lines here: J2's (+-28.6 N*m) would stretch the axis to
%  nearly three times the useful range and flatten the other curves onto zero.
%  The comparison against what is available lives in the band figure and tables.
figure("Name","Joint torque along the trajectory");
hT = plot(tvec, tauM.', "LineWidth", 1.2); grid on; hold on;
yline(0, "-", "Color", [0.75 0.75 0.75]);           % direction-reversal reference
% Instants at which the effector reaches the waypoints. minjerkpolytraj
% interpolates THROUGH the waypoints at the given times, so they land on tpts.
xline(tpts(2), "--", "A", "Color",[0.35 0.35 0.35], "LabelVerticalAlignment","bottom", ...
      "LabelOrientation","horizontal");   % upright label, not aligned with the line
xline(tpts(3), "--", "B", "Color",[0.35 0.35 0.35], "LabelVerticalAlignment","bottom", ...
      "LabelOrientation","horizontal");
xlabel("t [s]"); ylabel("Joint torque [N*m]");
lo = min(tauM(:)); hi = max(tauM(:)); mg = 0.08*max(hi-lo, eps);
xlim([0 Ttot]); ylim([lo-mg hi+mg]);                % framing fitted to the data
legend(hT, cfg.joints, "Location","eastoutside");   % only the 6 curves, not the yline
title(sprintf("Required torque along the S-curve profile (%.2f kg payload)", payload_kg));
hold off;

%% 6. Figure: the band per joint
%  LINEAR scale on purpose. J6 reads as zero, and that is the honest picture:
%  with no tool fitted, the last link is the bare end effector (20.6 g) and its
%  inertia is negligible next to the rest, so its required torque (~1e-4 N*m)
%  plays no part in the sizing. A log axis would make it look comparable to the
%  other joints and stretch the axis five decades for nothing.
figure("Name","Sizing band per joint");
bar([reqTraj.' reqEnv.' available.']); grid on;
set(gca,"XTickLabel",cfg.joints);
ylabel("Joint torque [N*m]");
legend("Trajectory (realistic)","Envelope (conservative)","Available","Location","northeast");
title("The arm lives between the trajectory and the envelope");

%% 7. Table: torque referred to the motor shaft
motorReq = reqEnv ./ (cfg.reduction .* cfg.transEff);
disp("=== Torque PER MOTOR [N*cm] (envelope, referred to the shaft before the reduction) ===");
disp(table((1:nJ).', (motorReq*100).', (cfg.opTorque*100).', (cfg.opTorque./motorReq).', cfg.opRPM.', ...
    'VariableNames', {'Motor','Req_Ncm','Op_Ncm','Margin','rpm_op'}));
fprintf("Payload capacity and safety factors are computed in PHASE 3.\n");
