function startup_flexid()
%STARTUP_FLEXID Add FlexIDM source folders to the MATLAB path.
%   Run this once from the repository root before using the examples.

root_dir = fileparts(mfilename('fullpath'));
addpath(genpath(fullfile(root_dir, 'src')));
addpath(fullfile(root_dir, 'config'));
addpath(fullfile(root_dir, 'examples'));
end
