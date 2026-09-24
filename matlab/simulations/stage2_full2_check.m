function stage2_full2_check()
%STAGE2_FULL2_CHECK Write two second-order-servo ('full2') trials for the MATLAB/Python cross-check.
root = setup_paths(); p = load_params();
S = jsondecode(fileread(fullfile(root, 'config', 'scenarios_ctrl.json')));
cases = S.cases; if ~iscell(cases), cases = num2cell(cases); end
out = fullfile(root, 'results', 'stage2'); if ~exist(out, 'dir'), mkdir(out); end
trials = {'S1a', 'LQR-kf', true; 'S4scurve', 'LQR-kf+FFp', true};
for k = 1:size(trials, 1)
    c = cases{cellfun(@(x) strcmp(x.id, trials{k,1}), cases)};
    [prof, ref_fun, z0, noise, drop] = bbp_scenario(S, c, p, trials{k,3});
    log = bbp_simulate(p, bbp_make_controller(trials{k,2}, p), prof, c.T, z0, ...
        struct('ref_fun', ref_fun, 'noise', noise, 'drop', drop, 'variant', 'full2'));
    writetable(log, fullfile(out, sprintf('%s__%s__full2_matlab.csv', c.id, strrep(trials{k,2}, '+', 'p'))));
end
end
