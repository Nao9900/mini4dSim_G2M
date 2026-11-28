function setup_path()
%SETUP_PATH Add mini4dSim MATLAB custom blocks, library, models, and tests to path.
    rootDir = fileparts(mfilename('fullpath'));
    addpath(fullfile(rootDir, 'blocks'));
    addpath(fullfile(rootDir, 'lib'));
    addpath(fullfile(rootDir, 'models'));
    addpath(fullfile(rootDir, 'tests'));
end
