function cfg = arm_config()
% ARM_CONFIG  Shared drivetrain configuration for the 6-DOF arm.
%
%   Single source of truth for MOTORS, GEARBOXES, REDUCTION, TRANSMISSION, the
%   DESIGN ACCELERATION PROFILE and the PAYLOAD/TOOL definition. Every phase and
%   study loads this file, so the numbers can never drift between them.
%
%   IMPORTANT — what does NOT live here:
%     * Link masses and inertias  -> they live in the URDF (ROS2_URDF/).
%       To change them, load a new URDF or edit it by hand; the phases only
%       DISPLAY them in a read-only table.
%     * Test trajectory, sample count, joint-limit overrides and safety-factor
%       targets -> those are PHASE-SPECIFIC and are edited inside each phase.
%
%   DATA QUALITY — read before quoting any number downstream:
%     * Reductions: supplier data, trusted.
%     * Motor operating points and efficiencies: supplier data / typical values.
%       There is no bench to measure them, so they are REFERENTIAL. Everything
%       derived from cfg.availJointTorque inherits that uncertainty.
%     * Rotor inertias: typical by NEMA frame, NOT datasheet. They matter: the
%       reflected inertia of J2 (0.048 kg*m^2) is a sizeable share of its total.
%
%   Joint order (used by every array below):
%     J1 base yaw | J2 shoulder | J3 elbow | J4 forearm roll | J5 wrist pitch | J6 tool roll
%
%   Edit the values in the USER PARAMETERS block. Units are in [brackets].

% =======================================================================
%  USER PARAMETERS  -  edit here
% =======================================================================

% --- Component model names (used only to label the result tables) ---
cfg.motorModel   = ["23HE30-2804S","24HS34-3008D","23HS22-2804D", ...
                    "17HS15-1684S-PG27","23HS22-1504S","17HS24-2104S"];
cfg.gearboxModel = ["-","EG23-G20-D8","EG23-G20-D8","PG27","-","-"];   % "-" = no gearbox

% --- Reduction train: total reduction = gearbox x belt ---
%  FINAL TRANSMISSION (2026-09-05, from Chapter 4.6 of the thesis, avance 04, and
%  the parts purchased in the BOM). Definitive ratios of the prototype and the
%  reference for every downstream development (firmware steps per joint
%  revolution, joint_limits.yaml, URDF effort/velocity limits, Anexo B):
%    J1  belt 30T -> 44T  (HTD 3M W10)     NOMINAL 1.5 (teeth give 1.467)
%    J2  gearbox EG23-G20-D8 20:1 + belt 44T -> 44T (HTD 5M W25)  1:1
%    J3  gearbox EG23-G20-D8 20:1 + belt 32T -> 32T (HTD 5M W15)  1:1
%    J4  planetary PG27 integrated, exact 26.85 (commercial "27:1"), no belt
%    J5  belt 30T -> 44T  (HTD 3M W10)     NOMINAL 1.5 (teeth give 1.467)
%    J6  direct
%  DECISION (Nacho, 2026-09-05): the belts are declared with their NOMINAL ratio
%  1.5, the same figure the thesis uses in Chapter 4.6 and Anexo B, so that every
%  document and this study quote one number. The exact tooth ratio differs by
%  2-3 % and changes no conclusion.
%  Until this date the file carried 3:1 on J1 and 2:1 on J5, design intentions
%  that never reached the BOM. The thesis figures of Section 7.2 (7.10 to 7.12,
%  Table 7.4) were produced with those ratios and must be regenerated.
%  J4: 26.85 is the EXACT PG27 planetary ratio; "27:1" is the rounded commercial
%  figure. Supplier data, trusted (unlike the efficiencies below).
%  FUTURE WORK: a larger belt ratio on J5 (2:1 or 3:1) would raise its available
%  torque and the payload, at the cost of wrist speed, a new pulley and a new
%  belt. The wrist geometry is frozen around the 30T/44T pair.
cfg.gearbox = [1      20   20   26.85  1      1];   % [-]  planetary gearbox ratio (1 = none)
cfg.belt    = [1.5    1    1    1      1.5    1];   % [-]  belt/pulley ratio       (1 = direct)

% --- Motor operating point (from each motor's torque-speed curve) ---
%  CAVEAT: hand-entered points. There is no bench to measure the real torque-speed
%  curves at 36 V with the DM542 drivers, so these come from supplier data. Every
%  available-torque figure downstream inherits their uncertainty.
%  J1 and J5 (2026-09-05): the operating speed follows the final belt ratio so the
%  joint keeps its 20 rpm design speed (20 rpm x 1.5 = 30 rpm at the motor).
%  Their torque values were read at 60 and 40 rpm; a stepper delivers at least
%  that torque at a lower speed, so keeping them is conservative. Re-read the
%  curves in Anexo A at 30 rpm if a sharper figure is needed.
cfg.opTorque = [1.80 1.60 0.75 0.30 1.00 0.50];    % [N*m] motor torque at the operating point
cfg.opRPM    = [30   400  400  540  30   20  ];    % [rpm] motor speed at that point

% --- Efficiencies ---
%  CAVEAT: REFERENTIAL estimates. The supplier does not publish gearbox efficiency,
%  so these are typical values by gearbox type (2-stage planetary ~0.94, 3-stage
%  PG27 ~0.80) times a belt/bearing factor. Declare them as such in the report.
cfg.transEff = [0.95 0.893 0.893 0.80 0.95 0.98];   % [-] NET motor->joint efficiency
cfg.gbEff    = [1    0.94  0.94  0.80 1    1   ];   % [-] gearbox-only efficiency (1 = none)

% --- Design acceleration profile (per joint) ---
%  Shared by Phase 2 (it sizes the trajectory time) and Phase 3 (it sizes the
%  torque envelope), so it lives here and cannot drift between them.
%
%  Profile "B2": shoulder and elbow at half acceleration, everything else at 2.0.
%  Why not a uniform 2.0: J5's torque is dominated by the INERTIAL COUPLING with
%  J2 and J3 (86% of its inertia term comes from those two accelerating, only 11%
%  from J5 itself). Halving J2/J3 buys +0.07 kg of payload and costs 0.04 s of
%  cycle time on the test trajectory (7.91 -> 7.95 s), because the trajectory
%  clock is set by other joints. A uniform 1.0 profile buys about the same
%  payload but costs 41% more cycle time.
cfg.jointAccel = [2.0 1.0 1.0 2.0 2.25 2.0];   % [rad/s^2] design acceleration per joint
%  J5 carries 2.25 rather than 2.00 so that blended motion has room. Cutting a
%  corner adds deceleration on top of the move itself, and J5 has the least
%  margin of any joint: at 2.00 the industrial planner refuses to blend even a
%  three-point route. It costs 0.31% of J5 torque, leaves the safety factor
%  unchanged to three decimals and capacity untouched at 0.570 kg, because 89%
%  of what J5 needs is gravity and acceleration does not touch that.
%  This vector must match joint_limits.yaml in arm_moveit_config: if the
%  simulator runs on different numbers, it is not simulating the arm sized here.

% --- Payload and tool (shared by Phases 2 and 3) ---
%  The model has NO tool (arm_no_tool.urdf), so the tool is declared here as a
%  point mass at a distance from the flange, along the tool axis (+X of the
%  effector). Overhang is the single most expensive design variable of this arm:
%  every 10 mm of payload offset costs ~35 g of payload, and every 25 g of tool
%  mass costs ~20 g. See load_terms.m.
%  DECISION (Nacho, 2026-09-09): no tool reserve. The declared SWL is the TOTAL
%  mass hanging from the flange (payload + any future tool), placed at
%  loadOffset. The 76 g servo at 15 mm used until 2026-09-09 was an assumption
%  of this project, never stated in the thesis, and is removed.
cfg.toolMass   = 0.0;     % [kg] no tool modelled (was 0.076, gripper servo, until 2026-09-09)
cfg.toolCoM    = 0.015;   % [m]  tool centre of mass, from the flange (unused while toolMass = 0)
cfg.loadOffset = 0.050;   % [m]  payload centre of mass, from the flange
cfg.swl        = 0.30;    % [kg] declared Safe Working Load, payload + future tool, at loadOffset
                          %      (Nacho, 2026-09-09, no tool reserve): torque FS 1.14 / load FS 1.30,
                          %      J5 critical; absolute capacity at 50 mm 0.389 kg, at the flange
                          %      0.556 kg. History: 0.45 kg with the 2:1 belt on J5; 0.25 kg from
                          %      2026-09-05 with the 1.5 belt and a 76 g tool reserve (FS 1.12).

% --- Coulomb friction per joint (placeholder; fill from bench measurements) ---
cfg.friction = [0 0 0 0 0 0];   % [N*m]  0 = no data yet

% --- Motor rotor inertia (typical values by NEMA frame; replace with datasheet) ---
cfg.rotorInertia = [5.0e-5 1.2e-4 2.8e-5 5.4e-6 2.8e-5 8.2e-6];   % [kg*m^2]

% --- Gearbox datasheet ratings (NaN where there is no gearbox) ---
cfg.gbRatedTorque = [NaN 30  30  3   NaN NaN];   % [N*m]   max permissible (continuous) OUTPUT torque
cfg.gbPeakTorque  = [NaN 60  60  5   NaN NaN];   % [N*m]   moment/peak permissible OUTPUT torque
cfg.gbBacklash    = [NaN 20  20  180 NaN NaN];   % [arcmin] no-load backlash (PG27 = 3 deg = 180')

% --- Where the absolute encoder sits (decides whether backlash is correctable) ---
%  true  = absolute encoder on the JOINT OUTPUT, after the gearbox. The loop reads
%          the true link angle, so the gearbox play is measurable and correctable:
%          it does NOT enter the TCP positioning budget.
%  false = encoder on the MOTOR SHAFT, before the gearbox. The loop is blind to the
%          play the gearbox introduces, so that backlash is a REAL positioning error.
%
%  J2, J3: encoder between the links -> compensated.
%  J4:     encoder on the motor shaft -> the 3 deg of the PG27 are unrecoverable.
%          This is the dominant accuracy limitation of the prototype.
%  J1, J5, J6: no gearbox, so this flag does not apply. NOTE: belt/pulley backlash
%          is NOT modelled anywhere; declare it as a gap if it becomes relevant.
%
%  CAVEAT for the report: an output-side encoder removes backlash from the STATIC
%  positioning error, not from the mechanics. The play still shows up as compliance
%  under external load and as a limit on control bandwidth on direction reversal.
cfg.encoderAtJointOutput = [false true true false false false];

% =======================================================================
%  DERIVED  -  no need to edit below
% =======================================================================
cfg.joints   = ["J1","J2","J3","J4","J5","J6"];
cfg.nJ       = 6;
cfg.reduction        = cfg.gearbox .* cfg.belt;                        % [-]   total motor->joint
cfg.availJointTorque = cfg.opTorque .* cfg.reduction .* cfg.transEff;  % [N*m] available at the joint
cfg.jointMaxVel_rpm  = cfg.opRPM ./ cfg.reduction;                     % [rpm] joint speed at the op point
cfg.jointMaxVel      = cfg.jointMaxVel_rpm * (2*pi/60);                % [rad/s]
cfg.reflInertia      = cfg.rotorInertia .* cfg.reduction.^2;           % [kg*m^2] rotor inertia seen at the joint
cfg.beltEff          = cfg.transEff ./ cfg.gbEff;                      % [-]   belt-only efficiency
end

% SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
% SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

% SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
% SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
