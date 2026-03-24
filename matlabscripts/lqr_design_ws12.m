%% ===== CONFIGURATION =====
clear; clc; close all;

% File Paths
lin_dir       = 'C:\Users\absaa3656\Documents\PhD\ROSCO\Examples\examples_ROM_linear\15MW_UMaineSemi_OP_Linear_WS_12';
lin_case_name = '15MW_UMaineSemi_OP_Linear_WS_12_0';
n_lin_files   = 36;
WS_op         = 12.0;   % Operating point wind speed (m/s)
T_max         = 300;   % Simulation duration (s)

%% ===== STEP 1: LOAD & APPLY MBC3 =====
lin_files = cell(n_lin_files, 1);
for i = 1:n_lin_files
    lin_files{i} = fullfile(lin_dir, sprintf('%s.%d.lin', lin_case_name, i));
end

[mbc_data, matData, FAST_linData] = fx_mbc3(lin_files);

% Full-order averaged matrices (after MBC3 fixed-frame transformation)
A_full = mbc_data.AvgA;
B_full = mbc_data.AvgB;
C_full = mbc_data.AvgC;
D_full = mbc_data.AvgD;

state_desc  = matData.DescStates;    % State descriptions  [nStates x 1]
input_desc  = matData.DescCntrlInpt; % Input descriptions  [nInputs x 1]
output_desc = matData.DescOutput;    % Output descriptions [nOutputs x 1]

fprintf('Full model — States: %d  Inputs: %d  Outputs: %d\n', ...
    length(state_desc), length(input_desc), length(output_desc));

%% ===== STEP 2: OPERATING POINT =====
x_op = FAST_linData(1).x_op(:);   % State operating point
u_op = FAST_linData(1).u_op(:);   % Input operating point
y_op = FAST_linData(1).y_op(:);   % Output operating point

if iscell(x_op), x_op = cellfun(@(x) x, x_op); end
if iscell(u_op), u_op = cellfun(@(x) x, u_op); end
if iscell(y_op), y_op = cellfun(@(x) x, y_op); end

%% ===== STEP 3: MODEL REDUCTION =====
% -------------------------------------------------------------------------
% STATES TO REMOVE:
%   DOF_GeAz position — pure integrator (azimuth angle, no restoring force)
%   DOF_TFA1          — tower fore-aft (not targeted by collective pitch LQR)
%   DOF_BF(1/2/3,1)   — blade flapwise modes (collective pitch plant reduced
%                        to platform + drivetrain for FOWT control)
%
% STATES TO KEEP:
%   DOF_Sg  — platform surge position & velocity
%   DOF_P   — platform pitch position & velocity
%   DOF_GeAz velocity — generator speed (primary controlled variable)
% -------------------------------------------------------------------------

remove_tags = {
    'DOF_GeAz)',    false;   % azimuth position  (pure integrator)
    'DOF_TFA1)',    false;   % tower FA position
    'DOF_TFA1)',    true;    % tower FA velocity
    'DOF_BF(1,1)',  false;   % blade 1 flap position
    'DOF_BF(1,1)',  true;    % blade 1 flap velocity
    'DOF_BF(2,1)',  false;   % blade 2 flap position (cosine tilt after MBC3)
    'DOF_BF(2,1)',  true;    % blade 2 flap velocity
    'DOF_BF(3,1)',  false;   % blade 3 flap position (sine tilt after MBC3)
    'DOF_BF(3,1)',  true;    % blade 3 flap velocity
};

% Helper: find state index by DOF tag and position/velocity flag
find_st = @(tag, vel, desc) find(cellfun(@(s) ...
    ~isempty(strfind(s, tag)) && ...
    (vel == contains(s, 'First time derivative', 'IgnoreCase', true)), desc), 1);

remove_idx = [];
for k = 1:size(remove_tags, 1)
    idx = find_st(remove_tags{k,1}, remove_tags{k,2}, state_desc);
    if ~isempty(idx), remove_idx(end+1) = idx; end
end
keep_st_idx = setdiff(1:size(A_full,1), unique(remove_idx));

% Reduced state matrices
A_red = A_full(keep_st_idx, keep_st_idx);
B_red = B_full(keep_st_idx, :);
state_desc_red = state_desc(keep_st_idx);

fprintf('Reduced model — States: %d (removed %d)\n', ...
    length(keep_st_idx), length(remove_idx));

% -------------------------------------------------------------------------
% OUTPUTS TO KEEP:
%   GenSpeed  — primary controlled variable (rotor speed)
%   PtfmSurge — platform surge displacement
%   PtfmPitch — platform pitch angle
%   TTDspFA   — tower top fore-aft displacement (monitoring)
%   GenPwr    — generator power (monitoring)
%   GenTq     — generator torque (monitoring)
% -------------------------------------------------------------------------
keep_out_tags = {'GenSpeed','PtfmSurge','PtfmPitch','TTDspFA','GenPwr','GenTq'};

keep_out_idx = [];
for k = 1:length(keep_out_tags)
    idx = find(contains(output_desc, keep_out_tags{k}, 'IgnoreCase', true), 1);
    if ~isempty(idx), keep_out_idx(end+1) = idx; end
end

% Apply output reduction to both full and reduced C/D
C_full_red = C_full(keep_out_idx, :);
D_full_red = D_full(keep_out_idx, :);
C_red      = C_full(keep_out_idx, keep_st_idx);
D_red      = D_full(keep_out_idx, :);
y_op_red   = y_op(keep_out_idx);
output_desc_red = output_desc(keep_out_idx);

%% ===== STEP 4: INPUT & OUTPUT CHANNEL INDICES =====
% Wind and pitch input indices (into full input vector)
idx_in_Wind      = find(contains(input_desc, 'wind speed',             'IgnoreCase', true), 1);
idx_in_PitchColl = find(contains(input_desc, 'collective blade-pitch', 'IgnoreCase', true), 1);
idx_in_Pitch1    = find(contains(input_desc, 'blade 1 pitch',          'IgnoreCase', true), 1);
idx_in_Pitch2    = find(contains(input_desc, 'blade 2 pitch',          'IgnoreCase', true), 1);
idx_in_Pitch3    = find(contains(input_desc, 'blade 3 pitch',          'IgnoreCase', true), 1);

% Output indices (into reduced output vector)
idx_out_GenSpeed  = find(contains(output_desc_red, 'GenSpeed',  'IgnoreCase', true), 1);
idx_out_PtfmSurge = find(contains(output_desc_red, 'PtfmSurge', 'IgnoreCase', true), 1);
idx_out_PtfmPitch = find(contains(output_desc_red, 'PtfmPitch', 'IgnoreCase', true), 1);
idx_out_TTDspFA   = find(contains(output_desc_red, 'TTDspFA',   'IgnoreCase', true), 1);
idx_out_GenPwr    = find(contains(output_desc_red, 'GenPwr',    'IgnoreCase', true), 1);
idx_out_GenTq     = find(contains(output_desc_red, 'GenTq',     'IgnoreCase', true), 1);

% Actuator column: collective pitch column of B (used in LQR)
if ~isempty(idx_in_PitchColl)
    B_ctrl = B_red(:, idx_in_PitchColl);
else
    B_ctrl = (B_red(:,idx_in_Pitch1) + B_red(:,idx_in_Pitch2) + B_red(:,idx_in_Pitch3)) / 3;
    idx_in_PitchColl = idx_in_Pitch1;
end

%% ===== STEP 5: LQR DESIGN =====
% Q penalises state deviations, R penalises pitch control effort
% Bryson's rule: Q(i,i) = weight / max_acceptable_deviation^2
%                R       = 1     / max_acceptable_pitch_perturbation^2

n_st = size(A_red, 1);

% Find key state indices in reduced model
idx_st_GenSpeed      = find_st('DOF_GeAz)', true,  state_desc_red);
idx_st_PtfmPitch_pos = find_st('DOF_P)',    false, state_desc_red);
idx_st_PtfmPitch_vel = find_st('DOF_P)',    true,  state_desc_red);
idx_st_PtfmSurge_pos = find_st('DOF_Sg)',   false, state_desc_red);
idx_st_PtfmSurge_vel = find_st('DOF_Sg)',   true,  state_desc_red);

% Max acceptable deviations (tune these to adjust controller aggressiveness)
max_dGenSpeed      = 0.05;         % rad/s  — ~0.5 rpm
max_dPtfmPitch     = deg2rad(1.0); % rad
max_dPtfmPitch_dot = deg2rad(0.5); % rad/s
max_dPtfmSurge     = 3.0;          % m
max_dPtfmSurge_dot = 0.5;          % m/s
max_dPitch_cmd     = deg2rad(5.0); % rad    — max pitch perturbation

% Relative priorities (higher = tighter regulation)
w_GenSpeed  = 10.0;   % primary
w_PtfmPitch =  3.0;   % secondary
w_PtfmSurge =  1.0;   % tertiary

Q = zeros(n_st);
Q(idx_st_GenSpeed,      idx_st_GenSpeed)      = w_GenSpeed  / max_dGenSpeed^2;
Q(idx_st_PtfmPitch_pos, idx_st_PtfmPitch_pos) = w_PtfmPitch / max_dPtfmPitch^2;
Q(idx_st_PtfmPitch_vel, idx_st_PtfmPitch_vel) = w_PtfmPitch / max_dPtfmPitch_dot^2;
Q(idx_st_PtfmSurge_pos, idx_st_PtfmSurge_pos) = w_PtfmSurge / max_dPtfmSurge^2;
Q(idx_st_PtfmSurge_vel, idx_st_PtfmSurge_vel) = w_PtfmSurge / max_dPtfmSurge_dot^2;
Q = (Q + Q') / 2;
R = 1 / max_dPitch_cmd^2;

[K_lqr, ~, eig_CL] = lqr(A_red, B_ctrl, Q, R);
A_cl = A_red - B_ctrl * K_lqr;

fprintf('LQR solved — CL unstable modes: %d  |  Max Re(λ): %+.6f\n', ...
    sum(real(eig_CL) > 0), max(real(eig_CL)));

%% ===== STEP 6: WIND PERTURBATION =====
dt    = 0.025;                      % Time step (must match OpenFAST DT)
t_sim = (0:dt:T_max)';

WS_after     = 12.5;   % Wind speed after ramp (m/s)
t_ramp_start = 50.0;   % Ramp start time (s)
t_ramp_end   = 60.0;   % Ramp end time (s)

wind_speed = interp1([0, t_ramp_start, t_ramp_end, 9999.9], ...
                     [WS_op, WS_op, WS_after, WS_after], t_sim, 'linear');

% Full input perturbation vector — only wind column is non-zero
u_pert = zeros(length(t_sim), length(u_op));
u_pert(:, idx_in_Wind) = wind_speed - WS_op;

%% ===== STEP 7: SIMULATE THREE MODELS =====
% Three systems compared:
%   Full OL  — full-order model, no control (open loop)
%   Red OL   — reduced-order model, no control
%   Red LQR  — reduced-order model with LQR pitch feedback

x0_full = zeros(size(A_full, 1), 1);   % Full model initial state (at OP)
x0_red  = zeros(n_st, 1);              % Reduced model initial state

% 1. Full model open-loop
sys_full_OL = ss(A_full, B_full, C_full_red, D_full_red);
[y_full_OL, ~] = lsim(sys_full_OL, u_pert, t_sim, x0_full);
y_full_OL = y_full_OL + y_op_red';     % Add operating point offset

% 2. Reduced model open-loop
sys_red_OL = ss(A_red, B_red, C_red, D_red);
[y_red_OL, ~] = lsim(sys_red_OL, u_pert, t_sim, x0_red);
y_red_OL = y_red_OL + y_op_red';

% 3. Reduced model closed-loop (LQR)
sys_red_CL = ss(A_cl, B_red, C_red, D_red);
[y_red_CL, ~, x_CL] = lsim(sys_red_CL, u_pert, t_sim, x0_red);
y_red_CL = y_red_CL + y_op_red';

% Recover LQR pitch command (absolute, in degrees)
u_lqr_delta = -(K_lqr * x_CL')';
u_lqr_deg   = rad2deg(u_lqr_delta + u_op(idx_in_PitchColl));
pitch_rate   = diff(u_lqr_deg) ./ diff(t_sim);

%% ===== STEP 8: PLOT — FULL vs REDUCED vs LQR =====
figure('Name', 'Model Comparison', 'Position', [50, 50, 1400, 900]);
sgtitle('Full Model vs Reduced Model vs LQR — WS 12 m/s Ramp', ...
    'FontSize', 13, 'FontWeight', 'bold');

sp = @(n) subplot(3,3,n);

sp(1); hold on; grid on;
plot(t_sim, y_full_OL(:,idx_out_GenSpeed), 'r--', 'LineWidth',1.5, 'DisplayName','Full OL');
plot(t_sim, y_red_OL(:,idx_out_GenSpeed),  'g-',  'LineWidth',1.5, 'DisplayName','Red OL');
plot(t_sim, y_red_CL(:,idx_out_GenSpeed),  'b-',  'LineWidth',1.5, 'DisplayName','Red LQR');
yline(y_op_red(idx_out_GenSpeed),'k:','LineWidth',1,'DisplayName','OP');
ylabel('GenSpeed (rpm)'); title('Generator Speed'); legend; xlabel('Time (s)');

sp(2); hold on; grid on;
plot(t_sim, y_full_OL(:,idx_out_PtfmPitch), 'r--', 'LineWidth',1.5);
plot(t_sim, y_red_OL(:,idx_out_PtfmPitch),  'g-',  'LineWidth',1.5);
plot(t_sim, y_red_CL(:,idx_out_PtfmPitch),  'b-',  'LineWidth',1.5);
yline(y_op_red(idx_out_PtfmPitch),'k:','LineWidth',1);
ylabel('PtfmPitch (deg)'); title('Platform Pitch'); xlabel('Time (s)');

sp(3); hold on; grid on;
plot(t_sim, y_full_OL(:,idx_out_PtfmSurge), 'r--', 'LineWidth',1.5);
plot(t_sim, y_red_OL(:,idx_out_PtfmSurge),  'g-',  'LineWidth',1.5);
plot(t_sim, y_red_CL(:,idx_out_PtfmSurge),  'b-',  'LineWidth',1.5);
yline(y_op_red(idx_out_PtfmSurge),'k:','LineWidth',1);
ylabel('PtfmSurge (m)'); title('Platform Surge'); xlabel('Time (s)');

sp(4); hold on; grid on;
plot(t_sim, y_full_OL(:,idx_out_GenTq), 'r--', 'LineWidth',1.5);
plot(t_sim, y_red_OL(:,idx_out_GenTq),  'g-',  'LineWidth',1.5);
plot(t_sim, y_red_CL(:,idx_out_GenTq),  'b-',  'LineWidth',1.5);
yline(y_op_red(idx_out_GenTq),'k:','LineWidth',1);
ylabel('GenTq (kN-m)'); title('Generator Torque'); xlabel('Time (s)');

sp(5); hold on; grid on;
plot(t_sim, y_full_OL(:,idx_out_TTDspFA), 'r--', 'LineWidth',1.5);
plot(t_sim, y_red_OL(:,idx_out_TTDspFA),  'g-',  'LineWidth',1.5);
plot(t_sim, y_red_CL(:,idx_out_TTDspFA),  'b-',  'LineWidth',1.5);
yline(y_op_red(idx_out_TTDspFA),'k:','LineWidth',1);
ylabel('TTDspFA (m)'); title('Tower Top FA'); xlabel('Time (s)');

sp(6); hold on; grid on;
plot(t_sim, y_full_OL(:,idx_out_GenPwr), 'r--', 'LineWidth',1.5);
plot(t_sim, y_red_OL(:,idx_out_GenPwr),  'g-',  'LineWidth',1.5);
plot(t_sim, y_red_CL(:,idx_out_GenPwr),  'b-',  'LineWidth',1.5);
yline(y_op_red(idx_out_GenPwr),'k:','LineWidth',1);
ylabel('GenPwr (kW)'); title('Generator Power'); xlabel('Time (s)');

sp(7); hold on; grid on;
plot(t_sim, u_lqr_deg, 'b-', 'LineWidth',1.5, 'DisplayName','LQR pitch');
yline(rad2deg(u_op(idx_in_PitchColl)),                           'k:',  'LineWidth',1,   'DisplayName','OP');
yline(rad2deg(u_op(idx_in_PitchColl)) + rad2deg(max_dPitch_cmd), 'r--', 'LineWidth',0.8, 'DisplayName','+limit');
yline(rad2deg(u_op(idx_in_PitchColl)) - rad2deg(max_dPitch_cmd), 'r--', 'LineWidth',0.8, 'DisplayName','-limit');
ylabel('Pitch (deg)'); title('LQR Pitch Command'); xlabel('Time (s)'); legend;

sp(8); hold on; grid on;
plot(t_sim, wind_speed, 'k-', 'LineWidth',1.5);
yline(WS_op,'b:','LineWidth',1);
ylabel('Wind (m/s)'); title('Wind Input'); xlabel('Time (s)');

sp(9); hold on; grid on;
plot(t_sim(2:end), pitch_rate, 'b-', 'LineWidth',1.0);
yline( 8,'r--','LineWidth',0.8,'DisplayName','+8 deg/s');
yline(-8,'r--','LineWidth',0.8,'DisplayName','-8 deg/s');
ylabel('Pitch Rate (deg/s)'); title('LQR Pitch Rate'); xlabel('Time (s)'); legend;