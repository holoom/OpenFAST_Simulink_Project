%% runFAST.m
% This script will run a single FAST simulation with the ROSCO Simulink
% controller.  A more in depth version can be found at https://github.com/dzalkind/matlab-toolbox/tree/master/Simulations

clear;

% [this_dir,~,~] = fileparts(mfilename('fullpath'));
this_dir = pwd;

% Compile FAST for use with simulink & mex using openfast docs
fast.FAST_SFuncDir     = 'C:\Users\absaa3656\Documents\PhD\openfast-4.1.2\glue-codes\simulink\src';  %%%% NEED FOR SIMULINK
fast.FAST_InputFile    = '\15MW_UMaineSemi_Cond10_WS12_from_Simulink_0.fst';   % FAST input file (ext=.fst)
fast.FAST_directory    = 'C:\Users\absaa3656\Documents\PhD\ROSCO\Examples\examples_compare_rosco\Sim_15MW_UMaineSemi_Cond10_WS12_from_Simulink';   % Path to fst directory files

% Simulink Parameters
% Model
simu.SimModel           = fullfile(this_dir,'..','simulink','ROSCO');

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

% %% Premake OutList for Simulink
% 
% OutList = {'Time'};
% OutList = [OutList;
%     Param.IWP.OutList;
%     Param.EDP.OutList;
%     Param.ADP.OutList;
%     Param.SvDP.OutList;
%     ];
% 
% for iOut = 2:length(OutList)
%     OutList{iOut} = OutList{iOut}(2:end-1); %strip "s
% end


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



