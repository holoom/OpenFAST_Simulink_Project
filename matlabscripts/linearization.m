%% process_lin_12_robust.m
% Robustly loads all 12 OpenFAST linearization files and generates the LTI model.
clear; clc;

% --- 1. CONFIGURATION ---
simDir   = 'C:\Users\absaa3656\Documents\PhD\ROSCO\Examples\Test_Cases\IEA-15-240-RWT\IEA-15-240-RWT-UMaineSemi\linearizations';
caseName = 'lin_12'; % The wind speed case prefix

% --- 2. FIND AND SORT FILES ---
% Find all files matching 'lin_12.*.lin'
filePattern = fullfile(simDir, [caseName, '.*.lin']);
dirData = dir(filePattern);

if isempty(dirData)
    error('No files found matching: %s', filePattern);
end

% Sort files naturally (1, 2, ... 10, 11, 12) instead of alphabetically (1, 10, 11, 12, 2...)
fileNames = {dirData.name};
[~, sortIdx] = sort(str2double(regexp(fileNames, '\d+', 'match', 'once'))); 
sortedFiles = fileNames(sortIdx);

% Create full paths
fullFilePaths = fullfile(simDir, sortedFiles);

fprintf('Found %d files for case %s.\n', length(fullFilePaths), caseName);

% --- 3. EXECUTE MBC ---
% Pass the explicit cell array of files. No guessing required.
[MBC, ~, FAST_linData] = fx_mbc3(fullFilePaths);

% --- 4. EXTRACT MATRICES ---
A = MBC.AvgA;
B = MBC.AvgB;
C = MBC.AvgC;
D = MBC.AvgD;

DescStates = MBC.DescStates;
% Robustly find Input Descriptions
if isfield(MBC, 'DescCntrlInpt'), DescInputs = MBC.DescCntrlInpt;
else, DescInputs = FAST_linData(1).DescCntrlInpt; end

% --- 5. REDUCE INPUTS (Collective Pitch) ---
% Sum Cols 4, 5, 6 (Blade 1,2,3 Pitch) -> Col 1
% Keep Col 8 (Gen Torque) -> Col 2
idx_Pitch  = [4, 5, 6];
idx_Torque = 8;

% Verify inputs are what we think they are
if ~contains(DescInputs{4}, 'pitch', 'IgnoreCase', true)
    error('Index 4 is not Pitch. Check DescInputs.');
end

B_red = [sum(B(:, idx_Pitch), 2), B(:, idx_Torque)];
D_red = [sum(D(:, idx_Pitch), 2), D(:, idx_Torque)];
Inputs_red = {'Collective Pitch (rad)', 'Gen Torque (Nm)'};

% --- 6. SAVE ---
outputFile = [caseName, '_sys_robust.mat'];
save(outputFile, 'A', 'B_red', 'C', 'D_red', 'DescStates', 'Inputs_red');

fprintf('Success. LTI model saved to: %s\n', outputFile);
fprintf('A Matrix Size: %d x %d\n', size(A));