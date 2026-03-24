%% ===== CONFIGURATION =====
clear; clc; close all;

lin_dir       = 'C:\Users\absaa3656\Documents\PhD\ROSCO\Examples\examples_ROM_linear\15MW_UMaineSemi_OP_Linear_WS_12_Gen_Surge_Pitch_DOF';
lin_case_name = '15MW_UMaineSemi_OP_Linear_WS_12_Gen_Surge_Pitch_DOF_0';
n_lin_files   = 36;

%% ===== LOAD & MBC3 =====
lin_files = cell(n_lin_files, 1);
for i = 1:n_lin_files
    lin_files{i} = fullfile(lin_dir, sprintf('%s.%d.lin', lin_case_name, i));
end
[mbc_data, matData, FAST_linData] = fx_mbc3(lin_files);

A = mbc_data.AvgA;
B = mbc_data.AvgB;

state_desc = matData.DescStates;
input_desc = matData.DescCntrlInpt;

u_op = FAST_linData(1).u_op(:);
if iscell(u_op), u_op = cellfun(@(x) x, u_op); end

%% ===== HELPER =====
find_st = @(tag, vel) find(cellfun(@(s) ...
    ~isempty(strfind(s, tag)) && ...
    (vel == contains(s, 'First time derivative', 'IgnoreCase', true)), ...
    state_desc), 1);

%% ===== STATE REDUCTION — remove azimuth position =====
idx_az_pos = find_st('DOF_GeAz)', false);
keep_st    = setdiff(1:size(A,1), idx_az_pos);

A          = A(keep_st, keep_st);
B          = B(keep_st, :);
state_desc = state_desc(keep_st);

% Redefine find_st to use updated state_desc
find_st = @(tag, vel) find(cellfun(@(s) ...
    ~isempty(strfind(s, tag)) && ...
    (vel == contains(s, 'First time derivative', 'IgnoreCase', true)), ...
    state_desc), 1);

%% ===== INPUT REDUCTION =====
idx_coll   = find(contains(input_desc, 'collective blade-pitch', 'IgnoreCase', true), 1);
B_ctrl     = B(:, idx_coll);
u_op_pitch = u_op(idx_coll);



%% ===== LQR WEIGHTS =====
% State vector (5 states):
%   1: DOF_Sg    platform surge position     (m)
%   2: DOF_P     platform pitch position     (rad)
%   3: DOF_Sg_d  platform surge velocity     (m/s)
%   4: DOF_P_d   platform pitch velocity     (rad/s)
%   5: DOF_GeAz  generator speed             (rad/s)

Q = diag([
    0.04;    % state 1: surge position       (m)      - less critical
    150.0;   % state 2: platform pitch pos   (rad)    - important for stability
    10;   % state 3: surge velocity       (m/s)    - less critical
    400.0;    % state 4: platform pitch vel   (rad/s)  - damp pitch motion
    150.0;   % state 5: generator speed      (rad/s)  - most important for power
]);

% R — pitch aggressiveness / actuator wear
R = 130;   % higher = smoother pitch, less wear

[K_lqr, ~, eig_CL] = lqr(A, B_ctrl, Q, R);

% Hard-coded fallback (update after tuning)
% K_lqr = [k_surge  k_pitch_pos  k_surge_vel  k_pitch_vel  k_genspeed]
fprintf('K_lqr = [%.6e  %.6e  %.6e  %.6e  %.6e]\n', ...
    K_lqr(1), K_lqr(2), K_lqr(3), K_lqr(4), K_lqr(5));
fprintf('Max CL Re(λ): %+.6f  |  Stable: %s\n', ...
    max(real(eig_CL)), ternary(max(real(eig_CL)) < 0, 'YES', 'NO'));

%% ===== REPORT =====
fprintf('LQR Gains:\n');
for i = 1:length(K_lqr)
    fprintf('  K(%d) = %+.6e  — %s\n', i, K_lqr(i), state_desc{i});
end
fprintf('\nPitch OP   : %.4f deg\n', rad2deg(u_op_pitch));
fprintf('Max CL Re(λ): %+.6f  |  Stable: %s\n', ...
    max(real(eig_CL)), ternary(max(real(eig_CL)) < 0, 'YES', 'NO'));

%% ===== EXPORT TO WORKSPACE =====
% x_op_red     — reduced state operating point (3x1)
% pitch_op_rad — collective pitch operating point (rad)
% K_lqr        — LQR gain vector (1x3)

x_op_i = FAST_linData(1).x_op(:);
if iscell(x_op_i), x_op_i = cellfun(@(x) x, x_op_i); end
x_op_red = x_op_i(keep_st);   % reduced state OP matching 3 kept states

pitch_op_rad = u_op(idx_coll); % collective pitch OP in radians

assignin('base', 'K_lqr',        K_lqr);
assignin('base', 'x_op_red',     x_op_red);
assignin('base', 'pitch_op_rad', pitch_op_rad);

fprintf('\nExported to workspace:\n');
fprintf('  K_lqr        = [%.4e  %.4e  %.4e]\n', K_lqr(1), K_lqr(2), K_lqr(3));
fprintf('  x_op_red     = [%.4e  %.4e  %.4e]\n', x_op_red(1), x_op_red(2), x_op_red(3));
fprintf('  pitch_op_rad = %.4f rad (%.4f deg)\n', pitch_op_rad, rad2deg(pitch_op_rad));
%% ===== STEP 8: RUN OPENFAST SIMULINK SIMULATION =====
% [this_dir,~,~] = fileparts(mfilename('fullpath'));
this_dir = pwd;

% Compile FAST for use with simulink & mex using openfast docs
fast.FAST_SFuncDir     = 'C:\Users\absaa3656\Documents\PhD\openfast-4.1.2\glue-codes\simulink\src';  %%%% NEED FOR SIMULINK
fast.FAST_InputFile    = '\15MW_UMaineSemi_Cond10_WS12_from_Simulink_0.fst';   % FAST input file (ext=.fst)
fast.FAST_directory    = 'C:\Users\absaa3656\Documents\PhD\ROSCO\Examples\examples_compare_rosco\Sim_15MW_UMaineSemi_Cond10_WS12_from_Simulink';   % Path to fst directory files

% Simulink Parameters
% Model
simu.SimModel           = fullfile(this_dir,'..','simulink','LqrModel');

% Script for loading parameters
simu.ParamScript        = fullfile(this_dir,'Utilities','load_ROSCO_params');

[ControlScriptPath,ControScript] = fileparts(simu.ParamScript);
addpath(ControlScriptPath);
addpath(fast.FAST_SFuncDir);
addpath('Utilities')
%% Read FAST Files & Load ROSCO Params from DISCON.IN

[Param,Cx] = ReadWrite_FAST(fast);

% Simulation Parameters
% simu.TMax   = Param.FP.Val{contains(Param.FP.Label,'TMax')};
simu.TMax   = 300;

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
%% ===== HELPER =====
function s = ternary(cond, s_true, s_false)
    if cond, s = s_true; else, s = s_false; end
end