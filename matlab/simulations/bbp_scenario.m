function [prof, ref_fun, z0, noise, drop] = bbp_scenario(S, c, p, use_noise)
%BBP_SCENARIO Build simulation inputs for one case of config/scenarios_ctrl.json (mirror of python scenarios.py).
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
if strcmp(c.profile, 'stationary')
    prof = bbp_stationary(c.T + 1.0);
else
    parts = strsplit(c.profile, ':');
    prof = bbp_out_and_back(parts{1}, p, 0.40, 0.5, 1.5, 2.0, str2double(parts{2}));
end
if ~isfield(c, 'ref') || isempty(c.ref)
    ref_fun = bbp_ref_with_derivs(@bbp_ref_zero, false);
elseif strcmp(c.ref.type, 'step')
    r = c.ref; ref_fun = bbp_ref_with_derivs(@(t) bbp_ref_step(t, r.xr, r.yr, r.t_step), false);
else
    r = c.ref; ref_fun = bbp_ref_with_derivs(@(t) bbp_ref_circle(t, r.radius, r.period, r.t_start, r.t_ramp), true);
end
z0 = zeros(6, 1); z0(1:numel(c.z0)) = c.z0(:);
N = round(c.T/p.sensor.sample_time);
if use_noise
    n = readmatrix(fullfile(root, S.noise_file), 'NumHeaderLines', 1);
    assert(N <= size(n, 1), 'noise file too short');
    noise = p.sensor.position_noise_std * n(1:N, :);
else
    noise = zeros(N, 2);
end
k = (0:N-1)';
if isfield(c, 'drop') && ~isempty(c.drop)
    d = c.drop;
    drop = mod(k, d.every) == d.offset | (k >= d.burst(1) & k < d.burst(2));
else
    drop = false(N, 1);
end
end
