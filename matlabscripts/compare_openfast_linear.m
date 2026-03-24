%% ===== CONFIGURATION =====
% clear; clc; close all;

config = struct();

% File Paths
config.openfast_case_dir = 'C:\Users\absaa3656\Documents\PhD\ROSCO\Examples\examples_compare_rosco\Sim_IEA15MW_Ramp_12to12.2ms_NoPitchCtrl_OP12';
config.lin_dir           = 'C:\Users\absaa3656\Documents\PhD\ROSCO\Examples\examples_ROM_linear\15MW_UMaineSemi_OP_Linear_WS_12_Gen_Surge_Pitch_DOF';
config.case_name         = 'IEA15MW_Ramp_12to12.2ms_NoPitchCtrl_OP12_0';
config.lin_case_name     = '15MW_UMaineSemi_OP_Linear_WS_12_Gen_Surge_Pitch_DOF_0';

% Simulation & Linearization Parameters
config.T_max       = 500;
config.n_lin_files = 36;
config.WS_op       = 12.0;   % m/s — must match lin file OP


%% ===== STEP 1: RUN OPENFAST NONLINEAR SIMULATION =====
fprintf('===== Running OpenFAST Nonlinear Simulation =====\n');

FAST_InputFileName = fullfile(config.openfast_case_dir, [config.case_name, '.fst']);
TMax               = config.T_max;
SimModel           = fullfile(pwd, '..', 'simulink', 'OpenLoop');

assignin('base', 'FAST_InputFileName', FAST_InputFileName);
assignin('base', 'TMax', TMax);

fprintf('Starting Simulink simulation for %.1f seconds...\n', TMax);
sim(SimModel, [0, TMax]);

fprintf('Reading OpenFAST output data...\n');

out_file_sfunc = fullfile(config.openfast_case_dir, [config.case_name, '.SFunc.outb']);

if exist(out_file_sfunc, 'file')
    [OutData, OutList] = ReadFASTbinary(out_file_sfunc);
else
    error('Could not find OpenFAST binary output file (.outb)!');
end

simout = struct();
for i = 1:length(OutList)
    simout.(OutList{i}) = OutData(:, i);
end

t_nl = simout.Time;
fprintf('Nonlinear simulation data loaded! Output channels: %d\n', length(OutList));

%% ===== STEP 2: LOAD LINEARIZATION FILES & APPLY MBC3 =====
fprintf('\n===== Loading Linearization Files =====\n');

lin_files = cell(config.n_lin_files, 1);
for i = 1:config.n_lin_files
    lin_files{i} = fullfile(config.lin_dir, ...
        sprintf('%s.%d.lin', config.lin_case_name, i));
    if ~exist(lin_files{i}, 'file')
        error('Linearization file not found: %s', lin_files{i});
    end
end

fprintf('Found %d linearization files. Applying MBC3...\n', config.n_lin_files);

try
    [mbc_data, matData, FAST_linData] = fx_mbc3(lin_files);
    fprintf('MBC3 transformation successful!\n');
catch ME
    error('MBC3 failed. Make sure OpenFAST matlab-toolbox is in your path.\nError: %s', ME.message);
end

A_avg = mbc_data.AvgA;
B_avg = mbc_data.AvgB;
C_avg = mbc_data.AvgC;
D_avg = mbc_data.AvgD;

state_desc  = matData.DescStates;
input_desc  = matData.DescCntrlInpt;
output_desc = matData.DescOutput;

fprintf('\nInput channels (%d):\n', length(input_desc));
for i = 1:min(5, length(input_desc))
    fprintf('  %d: %s\n', i, input_desc{i});
end
if length(input_desc) > 5, fprintf('  ... and %d more\n', length(input_desc) - 5); end

fprintf('\nOutput channels (%d):\n', length(output_desc));
for i = 1:min(10, length(output_desc))
    fprintf('  %d: %s\n', i, output_desc{i});
end
if length(output_desc) > 10, fprintf('  ... and %d more\n', length(output_desc) - 10); end


%% ===== STEP 3: EXTRACT OPERATING POINT =====
fprintf('\n===== Extracting Operating Point =====\n');

x_op = FAST_linData(1).x_op;
u_op = FAST_linData(1).u_op;
y_op = FAST_linData(1).y_op;

if iscell(x_op), x_op = cellfun(@(x) x, x_op); end
if iscell(u_op), u_op = cellfun(@(x) x, u_op); end
if iscell(y_op), y_op = cellfun(@(x) x, y_op); end

x_op = x_op(:); u_op = u_op(:); y_op = y_op(:);

fprintf('Linear model dimensions:\n  States (x): %d\n  Inputs (u): %d\n  Outputs (y): %d\n', ...
    length(x_op), length(u_op), length(y_op));

%% ===== STEP 4: MAP CHANNELS =====
fprintf('Mapping channels directly...\n');

idx_in_Wind      = find(contains(input_desc, 'wind speed',            'IgnoreCase', true), 1);
idx_in_Pitch1    = find(contains(input_desc, 'blade 1 pitch',         'IgnoreCase', true), 1);
idx_in_Pitch2    = find(contains(input_desc, 'blade 2 pitch',         'IgnoreCase', true), 1);
idx_in_Pitch3    = find(contains(input_desc, 'blade 3 pitch',         'IgnoreCase', true), 1);
idx_in_PitchColl = find(contains(input_desc, 'collective blade-pitch', 'IgnoreCase', true), 1);
idx_in_GenTq     = find(contains(input_desc, 'generator torque',      'IgnoreCase', true), 1);

idx_out_GenSpeed  = find(contains(output_desc, 'GenSpeed',  'IgnoreCase', true), 1);
idx_out_PtfmSurge = find(contains(output_desc, 'PtfmSurge', 'IgnoreCase', true), 1);
idx_out_PtfmPitch = find(contains(output_desc, 'PtfmPitch', 'IgnoreCase', true), 1);
idx_out_GenPwr    = find(contains(output_desc, 'GenPwr',    'IgnoreCase', true), 1);
idx_out_TTDspFA   = find(contains(output_desc, 'TTDspFA',   'IgnoreCase', true), 1);
idx_out_GenTq     = find(contains(output_desc, 'GenTq',     'IgnoreCase', true), 1);
idx_out_Pitch1    = find(contains(output_desc, 'Pitch1',    'IgnoreCase', true), 1);


%% ===== STEP 6: CREATE LINEAR STATE-SPACE MODEL =====
fprintf('\n===== Creating Linear State-Space Model =====\n');
sys_lin = ss(A_avg, B_avg, C_avg, D_avg);

%% ===== STEP 7: SIMULATE LINEAR MODEL =====
fprintf('\n===== Simulating Linear Model =====\n');
dt           = 0.025;    % s — must match OpenFAST DT
t_nl         = (0 : dt : config.T_max)';

% Ramp parameters — must match your Python .wnd file
WS_base      = config.WS_op;
WS_after     = 12.2;
t_ramp_start = 200.0;
t_ramp_end   = 200.05;

wind_speed_nl = interp1( ...
    [0, t_ramp_start, t_ramp_end, 9999.9], ...
    [WS_base, WS_base, WS_after, WS_after], ...
    t_nl, 'linear');

delta_wind = simout.Wind1VelX - WS_base;

% Full input perturbation matrix [nTime x nInputs] — wind column only
u_pert = zeros(length(t_nl), length(u_op));
u_pert(:, idx_in_Wind) = delta_wind;
[y_pert, t_lin, x_pert] = lsim(sys_lin, u_pert, t_nl, zeros(size(A_avg,1),1));

% Absolute response: add OP back
y_lin_abs = zeros(size(y_pert));
for i = 1:size(y_pert, 2)
    y_lin_abs(:, i) = y_pert(:, i) + y_op(i);
end

%% ===== STEP 8: PLOT RESULTS =====
fprintf('\n===== Plotting Comparisons =====\n');

figure('Name', 'Linear vs Nonlinear OpenFAST Response', 'Position', [100, 100, 1200, 900]);

% 1. GenSpeed
subplot(3, 2, 1); hold on; grid on;
plot(t_nl,  simout.GenSpeed,                 'k-',  'LineWidth', 1.5, 'DisplayName', 'OpenFAST');
plot(t_lin, y_lin_abs(:, idx_out_GenSpeed),  'r--', 'LineWidth', 1.5, 'DisplayName', 'Linear');
yline(y_op(idx_out_GenSpeed), 'b:', 'LineWidth', 1, 'DisplayName', 'OP');
ylabel('GenSpeed (rpm)', 'Interpreter', 'none', 'FontWeight', 'bold');
title('Generator Speed'); legend('Location', 'best');

% 2. GenTq
subplot(3, 2, 2); hold on; grid on;
plot(t_nl,  simout.TTDspFA,                    'k-',  'LineWidth', 1.5);
plot(t_lin, y_lin_abs(:, idx_out_TTDspFA),     'r--', 'LineWidth', 1.5);
yline(y_op(idx_out_TTDspFA), 'b:', 'LineWidth', 1);
ylabel('TTDspFA (m)', 'Interpreter', 'none', 'FontWeight', 'bold');
title('TTDspFA (Output)');

% 3. GenPwr
subplot(3, 2, 3); hold on; grid on;
plot(t_nl,  simout.GenPwr,                   'k-',  'LineWidth', 1.5);
plot(t_lin, y_lin_abs(:, idx_out_GenPwr),    'r--', 'LineWidth', 1.5);
yline(y_op(idx_out_GenPwr), 'b:', 'LineWidth', 1);
ylabel('GenPwr (kW)', 'Interpreter', 'none', 'FontWeight', 'bold');
title('Generator Power');

% 4. Blade Pitch 1
subplot(3, 2, 4); hold on; grid on;
plot(t_nl,  simout.BldPitch1,                'k-',  'LineWidth', 1.5);
plot(t_lin, y_lin_abs(:, idx_out_Pitch1),    'r--', 'LineWidth', 1.5);
yline(y_op(idx_out_Pitch1), 'b:', 'LineWidth', 1);
ylabel('BldPitch1 (deg)', 'Interpreter', 'none', 'FontWeight', 'bold');
title('Blade 1 Pitch (Output)');

% 5. PtfmSurge
subplot(3, 2, 5); hold on; grid on;
plot(t_nl,  simout.PtfmSurge,                'k-',  'LineWidth', 1.5);
plot(t_lin, y_lin_abs(:, idx_out_PtfmSurge), 'r--', 'LineWidth', 1.5);
yline(y_op(idx_out_PtfmSurge), 'b:', 'LineWidth', 1);
ylabel('PtfmSurge (m)', 'Interpreter', 'none', 'FontWeight', 'bold');
title('Platform Surge'); xlabel('Time (s)', 'FontWeight', 'bold');

% 6. PtfmPitch
subplot(3, 2, 6); hold on; grid on;
plot(t_nl,  simout.PtfmPitch,                'k-',  'LineWidth', 1.5);
plot(t_lin, y_lin_abs(:, idx_out_PtfmPitch), 'r--', 'LineWidth', 1.5);
yline(y_op(idx_out_PtfmPitch), 'b:', 'LineWidth', 1);
ylabel('PtfmPitch (deg)', 'Interpreter', 'none', 'FontWeight', 'bold');
title('Platform Pitch'); xlabel('Time (s)', 'FontWeight', 'bold');

sgtitle(sprintf('Linear vs Nonlinear — WS = %.0f m/s, No Pitch Control', config.WS_op), 'FontSize', 13);