%% runFAST.m
% This script will run a single FAST simulation with the ROSCO Simulink
% controller.  A more in depth version can be found at https://github.com/dzalkind/matlab-toolbox/tree/master/Simulations
clear;close all;clc;
addpath(genpath('C:\Users\absaa3656\Documents\PhD\matlab-toolbox'));
addpath('C:\Users\absaa3656\Documents\PhD\openfast-4.1.2\OpenFAST v4.1.2');
addpath('C:\Users\absaa3656\Documents\PhD\openfast-4.1.2\glue-codes\simulink');
% [this_dir,~,~] = fileparts(mfilename('fullpath'));
this_dir = pwd;
% Compile FAST for use with simulink & mex using openfast docs
fast.FAST_SFuncDir     = 'C:\Users\absaa3656\Documents\PhD\openfast-4.1.2\glue-codes\simulink\src';  %%%% NEED FOR SIMULINK
fast.FAST_InputFile    = '15MW_UMaineSemi_Simulink_WS_12_0.fst';   % FAST input file (ext=.fst)
fast.FAST_directory    = 'C:\Users\absaa3656\Documents\PhD\OpenFAST_Simulink_Project\output\examples_from_simulink\15MW_UMaineSemi_Simulink_WS_12';   % Path to fst directory files
% Simulink Parameters
% Model
simu.SimModel           = fullfile(this_dir,'..','simulink','ModelIdentification');
% Script for loading parameters
simu.ParamScript        = fullfile(this_dir,'Utilities','load_ROSCO_params');
%% Simulink Setup
[ControlScriptPath,ControScript] = fileparts(simu.ParamScript);
addpath(ControlScriptPath);
addpath(fast.FAST_SFuncDir);
addpath('Utilities')
%% Read FAST Files & Load ROSCO Params from DISCON.IN
[Param,Cx] = ReadWrite_FAST(fast);
% Simulation Parameters
simu.TMax   = 3000;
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

%% PRBS GENERATION — added for closed-loop identification
% Based on Wakui et al. (2021) methodology
% IEA 15MW parameters from NREL/TP-5000-756983 

Ts_sim  = simu.dt;          % simulation timestep from .fst (e.g. 0.0125 s)
Ts_prbs = 0.1;              % PRBS sample time (matches Wakui et al.)
T_clock = 10;               % switching period in seconds (matches Wakui et al.)
T_total = simu.TMax;        % match simulation duration
T_warmup = 200;             % seconds before PRBS activates (let transients die)

% Number of PRBS samples at Ts_prbs resolution
N_prbs_samples = round(T_total / Ts_prbs);

% idinput band parameter: fraction of Nyquist frequency
% Nyquist at Ts_prbs=0.1s is 5 Hz
% PRBS upper cutoff = 1/(2*T_clock) = 0.05 Hz → 0.05/5 = 0.01
w_high = (1/(2*T_clock)) / (1/(2*Ts_prbs));

% Amplitudes
% IEA 15MW rated torque ~ 18,950 kNm (direct drive, no gearbox)
% Blade pitch: ±2 deg (conservative start — paper used ±3 deg on 5MW)
% Torque: ±500 kNm = ~2.6% of rated (paper used ~7% on 5MW — scale down for 15MW)
amp_pitch  = degtorad(2.0);    % deg
amp_torque = 500e3;    % kNm

% Generate blade pitch PRBS
rng(42);  % fixed seed for reproducibility
u_prbs_pitch_raw = idinput(N_prbs_samples, 'prbs', [0, w_high], [-amp_pitch, amp_pitch]);

% Generate torque PRBS — decorrelate by circular shift of half sequence
% N_seq = 255 samples at Ts_prbs, clock ticks every T_clock/Ts_prbs = 100 samples
shift_samples    = round(255/2) * round(T_clock/Ts_prbs);
u_prbs_torque_raw = circshift(u_prbs_pitch_raw, shift_samples);
u_prbs_torque_raw = (u_prbs_torque_raw / amp_pitch) * amp_torque;

% Upsample from Ts_prbs to Ts_sim using zero-order hold (staircase — correct for PRBS)
upsample_factor   = round(Ts_prbs / Ts_sim);
t_sim_vec         = (0 : round(T_total/Ts_sim)-1)' * Ts_sim;
N_sim_samples     = length(t_sim_vec);

u_prbs_pitch_sim  = repelem(u_prbs_pitch_raw,  upsample_factor);
u_prbs_torque_sim = repelem(u_prbs_torque_raw, upsample_factor);

% Trim to exact simulation length
u_prbs_pitch_sim  = u_prbs_pitch_sim(1:N_sim_samples);
u_prbs_torque_sim = u_prbs_torque_sim(1:N_sim_samples);

% Zero out PRBS during warm-up period
warmup_samples = round(T_warmup / Ts_sim);
u_prbs_pitch_sim(1:warmup_samples)  = 0;
u_prbs_torque_sim(1:warmup_samples) = 0;

% Pack into timeseries — From Workspace blocks in ROSCO.slx read these
prbs_pitch_ts  = timeseries(u_prbs_pitch_sim,  t_sim_vec);
prbs_torque_ts = timeseries(u_prbs_torque_sim, t_sim_vec);

fprintf('\n--- PRBS Ready ---\n');
fprintf('  Blade pitch:      +/-%.1f deg,  clock = %ds\n', amp_pitch,  T_clock);
fprintf('  Generator torque: +/-%.0f kNm, clock = %ds\n', amp_torque, T_clock);
fprintf('  PRBS active from: %.0f s to %.0f s\n', T_warmup, T_total);
fprintf('  prbs_pitch_ts and prbs_torque_ts loaded into workspace\n');
fprintf('------------------\n\n');
%% Plot PRBS Signals — Verification
% Run this section after PRBS generation to verify signals before simulation

t_prbs_vec = (0:N_prbs_samples-1)' * Ts_prbs;   % time at PRBS rate for plotting

figure('Name','PRBS Verification','NumberTitle','off','Position',[100 100 1200 800]);

% --- Blade Pitch PRBS (raw at Ts_prbs) -----------------------------------
subplot(3,2,1)
stairs(t_prbs_vec/60, u_prbs_pitch_raw)
xlabel('Time (min)'); ylabel('deg')
title('Blade Pitch PRBS — Raw (0.1 s rate)')
grid on
yline( amp_pitch, 'r--', '+amp')
yline(-amp_pitch, 'r--', '-amp')
ylim([-amp_pitch*1.5, amp_pitch*1.5])

% --- Generator Torque PRBS (raw at Ts_prbs) ------------------------------
subplot(3,2,2)
stairs(t_prbs_vec/60, u_prbs_torque_raw)
xlabel('Time (min)'); ylabel('kNm')
title('Generator Torque PRBS — Raw (0.1 s rate)')
grid on
yline( amp_torque, 'r--', '+amp')
yline(-amp_torque, 'r--', '-amp')
ylim([-amp_torque*1.5, amp_torque*1.5])

% --- Upsampled signals (first 100 s only — to see staircase at sim rate) -
idx_zoom = t_sim_vec <= 100;

subplot(3,2,3)
stairs(t_sim_vec(idx_zoom), u_prbs_pitch_sim(idx_zoom))
xlabel('Time (s)'); ylabel('deg')
title(sprintf('Blade Pitch PRBS — Upsampled (%.4f s rate, first 100 s)', Ts_sim))
grid on
yline( amp_pitch, 'r--')
yline(-amp_pitch, 'r--')
ylim([-amp_pitch*1.5, amp_pitch*1.5])

subplot(3,2,4)
stairs(t_sim_vec(idx_zoom), u_prbs_torque_sim(idx_zoom))
xlabel('Time (s)'); ylabel('kNm')
title(sprintf('Generator Torque PRBS — Upsampled (%.4f s rate, first 100 s)', Ts_sim))
grid on
yline( amp_torque, 'r--')
yline(-amp_torque, 'r--')
ylim([-amp_torque*1.5, amp_torque*1.5])

% --- Cross-correlation — should be near zero for independent signals ------
subplot(3,2,5)
max_lag = round(N_prbs_samples * 0.1);   % check up to 10% of signal length
[xcf, lags] = xcorr(u_prbs_pitch_raw, u_prbs_torque_raw, max_lag, 'normalized');
stem(lags, xcf, 'k', 'MarkerSize', 2, 'LineWidth', 0.5)
xlabel('Lag (samples at 0.1 s)'); ylabel('Normalised correlation')
title('Cross-correlation: Pitch vs Torque PRBS (should be ~0)')
grid on
yline( 0.1, 'r--', 'threshold')
yline(-0.1, 'r--')
ylim([-0.3, 0.3])

% --- Power spectral density — check frequency content --------------------
subplot(3,2,6)
[psd_pitch,  f_pitch]  = pwelch(u_prbs_pitch_raw,  [], [], [], 1/Ts_prbs);
[psd_torque, f_torque] = pwelch(u_prbs_torque_raw, [], [], [], 1/Ts_prbs);
semilogy(f_pitch,  psd_pitch,  'b', 'LineWidth', 1.5); hold on
semilogy(f_torque, psd_torque, 'r', 'LineWidth', 1.5); hold off
xlabel('Frequency (Hz)'); ylabel('PSD')
title('Power Spectral Density — PRBS signals')
legend('Blade Pitch','Gen Torque','Location','southwest')
grid on
xline(1/T_clock,        'k--', 'f_{clock}')        % 0.1 Hz — upper cutoff
xline(0.038,            'm--', 'f_{plat pitch}')    % platform pitch
xline(0.0093,           'g--', 'f_{surge}')         % platform surge
xlim([1e-4, 1/(2*Ts_prbs)])

sgtitle(sprintf('PRBS Verification — 15MW at 12 m/s | amp pitch = ±%.1f deg | amp torque = ±%.0f kNm', ...
        amp_pitch, amp_torque))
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
