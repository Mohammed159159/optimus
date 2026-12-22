% STARTUP  Initialize MATLAB path for the Optimus MATLAB/Simulink stack.
%   Run this once per MATLAB session from the repository root:
%       >> startup

rootDir = fileparts(mfilename('fullpath'));
addpath(rootDir);
addpath(fullfile(rootDir, 'config'));
addpath(fullfile(rootDir, 'scripts'));
addpath(fullfile(rootDir, 'models'));

fprintf('[Optimus] Path initialized: %s\n', rootDir);
