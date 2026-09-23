function root = setup_paths()
%SETUP_PATHS Add all project MATLAB folders to the path; returns the repository root.
here = fileparts(mfilename('fullpath'));
addpath(genpath(here));
root = fileparts(here);
end
