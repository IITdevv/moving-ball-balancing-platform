function p = load_params(overrides, path)
%LOAD_PARAMS Load config/parameters.json and add derived quantities (gamma, k, rim).
%   overrides: cell array {'ball.inertia_coeff', 2/3, ...} applied before derivation.
if nargin < 2 || isempty(path)
    path = fullfile(fileparts(fileparts(fileparts(mfilename('fullpath')))), 'config', 'parameters.json');
end
p = jsondecode(fileread(path));
if nargin >= 1 && ~isempty(overrides)
    for i = 1:2:numel(overrides)
        keys = strsplit(overrides{i}, '.');
        p = setfield(p, keys{:}, overrides{i+1});
    end
end
p.gamma = 1 / (1 + p.ball.inertia_coeff);
p.k = p.gamma * p.gravity;
p.rim = p.plate.half_width - p.ball.radius;
end
