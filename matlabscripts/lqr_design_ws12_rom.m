%% ===== CONFIGURATION =====
clear; clc; close all;
lin_dir      = 'C:\Users\absaa3656\Documents\PhD\ROSCO\Examples\examples_ROM_linear\15MW_UMaineSemi_OP_Linear_WS_12';
lin_case     = '15MW_UMaineSemi_OP_Linear_WS_12_0';
n_lin_files  = 36;

%% ===== STEP 1: LOAD LINEARIZATION FILES & APPLY MBC3 =====
lin_files = cell(n_lin_files, 1);
for i = 1:n_lin_files
    lin_files{i} = fullfile(lin_dir, sprintf('%s.%d.lin', lin_case, i));
end

[mbc_data, matData, FAST_linData] = fx_mbc3(lin_files);

A_full      = mbc_data.AvgA;
B_full      = mbc_data.AvgB;
C_full      = mbc_data.AvgC;
D_full      = mbc_data.AvgD;
state_desc  = matData.DescStates;
input_desc  = matData.DescCntrlInpt;
output_desc = matData.DescOutput;
n_st_full   = size(A_full, 1);

%% ===== STEP 2: EXTRACT OPERATING POINT =====
x_op = FAST_linData(1).x_op;
u_op = FAST_linData(1).u_op;
y_op = FAST_linData(1).y_op;

if iscell(x_op), x_op = cellfun(@(x) x, x_op); end
if iscell(u_op), u_op = cellfun(@(x) x, u_op); end
if iscell(y_op), y_op = cellfun(@(x) x, y_op); end

x_op = x_op(:);
u_op = u_op(:);
y_op = y_op(:);

%% ===== STEP 3: FIND COLLECTIVE PITCH INPUT =====
idx_in_PitchColl = find(contains(input_desc, 'collective blade-pitch', 'IgnoreCase', true), 1);
if isempty(idx_in_PitchColl)
    % fallback: average of individual blade pitch columns
    idx_p1 = find(contains(input_desc, 'blade 1 pitch', 'IgnoreCase', true), 1);
    idx_p2 = find(contains(input_desc, 'blade 2 pitch', 'IgnoreCase', true), 1);
    idx_p3 = find(contains(input_desc, 'blade 3 pitch', 'IgnoreCase', true), 1);
    B_ctrl = (B_full(:,idx_p1) + B_full(:,idx_p2) + B_full(:,idx_p3)) / 3;
    idx_in_PitchColl = idx_p1;
else
    B_ctrl = B_full(:, idx_in_PitchColl);
end
pitch_op_rad = u_op(idx_in_PitchColl);

%% ===== STEP 4: FIND AND REMOVE AZIMUTH POSITION STATE =====
% Helper: find state index by DOF tag and whether it is a velocity
find_st = @(tag, vel) find(cellfun(@(s) ...
    ~isempty(strfind(s, tag)) && ...
    (vel == contains(s, 'First time derivative', 'IgnoreCase', true)), ...
    state_desc), 1);

% Find all blade DOF state indices (DOF_BF and DOF_BE in state_desc)
idx_blade = find(cellfun(@(s) ...
    contains(s, 'DOF_BF', 'IgnoreCase', true) || ...
    contains(s, 'DOF_BE', 'IgnoreCase', true), ...
    state_desc));

% Azimuth POSITION increases monotonically — no meaningful setpoint.
% Including it causes LQR to regulate shaft angle to zero (wrong).
% We remove it and keep the azimuth VELOCITY (= generator speed).
idx_az_pos  = find_st('DOF_GeAz)', false);   % position — REMOVE
idx_remove = union(idx_az_pos, idx_blade);

keep_idx   = setdiff(1:n_st_full, idx_remove);
n_st_red    = length(keep_idx);

% Reduced matrices
A_red      = A_full(keep_idx, keep_idx);
B_ctrl_red = B_ctrl(keep_idx);
x_op_red   = x_op(keep_idx);

% Remap state indices to reduced dimension
remap = zeros(n_st_full, 1);
remap(keep_idx) = 1:n_st_red;

state_desc_red = state_desc(keep_idx);

fprintf('Full states: %d  |  Removed: index %d (%s)  |  Reduced states: %d\n', ...
    n_st_full, idx_az_pos, state_desc{idx_az_pos}, n_st_red);


%% ===== STEP 5: BUILD Q AND R (BRYSON'S RULE) =====
% Max acceptable deviations per state
max_dGenSpeed      = 0.05;           % rad/s  — generator speed (PRIMARY)
max_dPtfmPitch     = deg2rad(1.0);   % rad    — platform pitch position
max_dPtfmPitch_dot = deg2rad(0.5);   % rad/s  — platform pitch velocity
max_dPtfmSurge     = 3.0;            % m      — platform surge position
max_dPtfmSurge_dot = 0.5;            % m/s    — platform surge velocity
max_dTowerFA       = 0.3;            % m      — tower FA position
max_dTowerFA_dot   = 0.1;            % m/s    — tower FA velocity
max_dPitch_cmd     = deg2rad(3.0);   % rad    — max pitch perturbation (R)

% Relative weights (increase to penalise that state more)
w_GenSpeed  = 10.0;
w_PtfmPitch =  0;
w_TowerFA   =  0;
w_PtfmSurge =  0;

% Get reduced indices for each DOF
i_GenSpd  = remap(find_st('DOF_GeAz)', true));
i_PpPos   = remap(find_st('DOF_P)',    false));
i_PpVel   = remap(find_st('DOF_P)',    true));
i_SgPos   = remap(find_st('DOF_Sg)',   false));
i_SgVel   = remap(find_st('DOF_Sg)',   true));
i_TfPos   = remap(find_st('DOF_TFA1)',  false));
i_TfVel   = remap(find_st('DOF_TFA1)',  true));

Q = zeros(n_st_red);
Q(i_GenSpd, i_GenSpd) = w_GenSpeed  / max_dGenSpeed^2;
Q(i_PpPos,  i_PpPos)  = w_PtfmPitch / max_dPtfmPitch^2;
Q(i_PpVel,  i_PpVel)  = w_PtfmPitch / max_dPtfmPitch_dot^2;
Q(i_SgPos,  i_SgPos)  = w_PtfmSurge / max_dPtfmSurge^2;
Q(i_SgVel,  i_SgVel)  = w_PtfmSurge / max_dPtfmSurge_dot^2;
Q(i_TfPos,  i_TfPos)  = w_TowerFA   / max_dTowerFA^2;
Q(i_TfVel,  i_TfVel)  = w_TowerFA   / max_dTowerFA_dot^2;
Q = (Q + Q') / 2;

R = 1 / max_dPitch_cmd^2;

%% ===== STEP 6: SOLVE LQR =====
[K_lqr, ~, eig_CL] = lqr(A_red, B_ctrl_red, Q, R);

fprintf('Closed-loop unstable modes: %d\n', sum(real(eig_CL) > 0));
fprintf('Most negative CL Re(lambda): %+.6f rad/s\n', max(real(eig_CL)));

%% ===== STEP 7: EXPORT TO WORKSPACE FOR SIMULINK =====
% In Simulink, extract the reduced states from OpenFAST outputs,
% subtract x_op_red, multiply by K_lqr, then add pitch_op_rad:
%
%   x_red     = x_openfast(keep_idx)        % select kept state indices
%   dx        = x_red - x_op_red            % deviation from OP
%   pitch_cmd = pitch_op_rad - K_lqr * dx   % LQR command

assignin('base', 'K_lqr',       K_lqr);
assignin('base', 'x_op_red',    x_op_red);
assignin('base', 'pitch_op_rad',pitch_op_rad);
assignin('base', 'keep_idx',    keep_idx);

fprintf('\nExported to workspace: K_lqr [1x%d], x_op_red [%dx1], pitch_op_rad, keep_idx\n', ...
    n_st_red, n_st_red);
fprintf('pitch_op_rad = %.4f rad (%.4f deg)\n', pitch_op_rad, rad2deg(pitch_op_rad));

%% ===== STEP 8: RUN OPENFAST SIMULINK SIMULATION =====
% openfast_case_dir  = 'C:\Users\absaa3656\Documents\PhD\ROSCO\Examples\examples_simulink\Sim_15MW_UMaineSemi_Cond08_WS12_Simulink';
% case_name          = '15MW_UMaineSemi_Cond08_WS12_Simulink_0';
% SimModel           = fullfile(pwd, 'Simulink', 'OpenLoop');   % <-- update to your CL model
% TMax               = 300;
% % Script for loading parameters
% ParamScript        = fullfile(this_dir,'Utilities','load_ROSCO_params');


% [this_dir,~,~] = fileparts(mfilename('fullpath'));
this_dir = pwd;

% Compile FAST for use with simulink & mex using openfast docs
fast.FAST_SFuncDir     = 'C:\Users\absaa3656\Documents\PhD\openfast-4.1.2\glue-codes\simulink\src';  %%%% NEED FOR SIMULINK
fast.FAST_InputFile    = '\15MW_UMaineSemi_Cond10_WS12_from_Simulink_0.fst';   % FAST input file (ext=.fst)
fast.FAST_directory    = 'C:\Users\absaa3656\Documents\PhD\ROSCO\Examples\examples_compare_rosco\Sim_15MW_UMaineSemi_Cond10_WS12_from_Simulink';   % Path to fst directory files

% Simulink Parameters
% Model
simu.SimModel           = fullfile(this_dir,'..','simulink','OpenLoop');

% Script for loading parameters
simu.ParamScript        = fullfile(this_dir,'Utilities','load_ROSCO_params');

[ControlScriptPath,ControScript] = fileparts(simu.ParamScript);
addpath(ControlScriptPath);
addpath(fast.FAST_SFuncDir);
addpath('Utilities')
%% Read FAST Files & Load ROSCO Params from DISCON.IN

[Param,Cx] = ReadWrite_FAST(fast);

% Simulation Parameters
simu.TMax   = Param.FP.Val{contains(Param.FP.Label,'TMax')};
simu.dt   = Param.FP.Val{contains(Param.FP.Label,'DT')};
[R,F] = feval(ControScript,Param,simu);

%% Robust OutList Generation
OutList = {'Time'};
allFields = fieldnames(Param);
for i = 1:length(allFields)
    % Dynamically find every module that has an OutList
    if isfield(Param.(allFields{i}), 'OutList')
        OutList = [OutList; Param.(allFields{i}).OutList(:)];
    end
end
 

% Check the length in the Command Window
fprintf('Current OutList length: %d\n', length(OutList));

%% Exectute FAST

% Using Simulink/S_Func
FAST_InputFileName = [fast.FAST_directory,filesep,fast.FAST_InputFile];
TMax               = simu.TMax;

SimulinkModel = simu.SimModel;

Out         = sim(SimulinkModel, 'StopTime', num2str(simu.TMax));
sigsOut     = get(Out,'sigsOut');   %internal control signals

%% Get OutData

SFuncOutStr = '.SFunc';

% Try text first, then binary
[OutData,OutList] = ReadFASTtext([fast.FAST_directory,filesep,fast.FAST_InputFile(1:end-4),SFuncOutStr,'.out']);
if isempty(OutData)
    [OutData,OutList] = ReadFASTbinary([fast.FAST_directory,filesep,fast.FAST_InputFile(1:end-4),SFuncOutStr,'.outb']);
end

% Dump data to structure
for i = 1:length(OutList)
    simout.(OutList{i}) = OutData(:,i);
end

%% Plot
Pl_FastPlots(simout)