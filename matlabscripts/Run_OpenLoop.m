% make sure the OpenFAST directory where the FAST_SFunc.mex* file is located
% is in the MATLAB path (also make sure any other OpenFAST library files that
% are needed are on the MATLAB path)
%    (relative path names are not recommended in addpath()):
% addpath('../../../build/bin'); % install location for Windows Visual Studio builds
% addpath(genpath('../../../install')); % cmake default install location

% these variables are defined in the OpenLoop model's FAST_SFunc block:
this_dir = pwd;
FAST_InputFileName = 'C:\Users\absaa3656\Documents\PhD\ROSCO\Examples\Test_Cases\IEA-15-240-RWT\IEA-15-240-RWT-UMaineSemi\IEA-15-240-RWT-UMaineSemi.fst';
TMax               = 300; % seconds
SimModel           = fullfile(this_dir,'..','simulink','OpenLoop');
sim(SimModel,[0,TMax]);
