function T = run_control_matrix(gate, animate)
%RUN_CONTROL_MATRIX Run a gate's controller x case matrix (mirror of python/scripts/run_control_matrix.py).
%   animate: cell array of 'case:ctrl' entries to render as MPEG-4.
if nargin < 2, animate = {}; end
root = setup_paths();
p = load_params();
S = jsondecode(fileread(fullfile(root, 'config', 'scenarios_ctrl.json')));
g = S.gates.(gate);
variant = 'full'; if isfield(g, 'variant'), variant = g.variant; end
out = fullfile(root, 'results', gate); if ~exist(out, 'dir'), mkdir(out); end
rows = {};
for ci = 1:numel(g.cases)
    cases = S.cases; if ~iscell(cases), cases = num2cell(cases); end
    c = cases{cellfun(@(x) strcmp(x.id, g.cases{ci}), cases)};
    [prof, ref_fun, z0, noise, drop] = bbp_scenario(S, c, p, g.noise);
    for k = 1:numel(g.controllers)
        cid = g.controllers{k};
        ctl = bbp_make_controller(cid, p);
        [log, clog, info] = bbp_simulate(p, ctl, prof, c.T, z0, struct('ref_fun', ref_fun, 'noise', noise, 'drop', drop, 'variant', variant));
        writetable(log, fullfile(out, sprintf('%s__%s_matlab.csv', c.id, strrep(cid, '+', 'p'))));
        tes = 0; if isfield(c, 't_eval_start'), tes = c.t_eval_start; end
        tst = NaN; if isfield(c, 'ref') && isfield(c.ref, 't_step'), tst = c.ref.t_step; end
        m = bbp_metrics(log, clog, info, p, c.kind, tes, tst);
        % reduced (quasi-static) model with identical inputs -> assumption-A1 deviation
        log_q = bbp_simulate(p, bbp_make_controller(cid, p), prof, c.T, z0, ...
            struct('ref_fun', ref_fun, 'noise', noise, 'drop', drop, 'variant', 'servo'));
        a1 = bbp_a1_check(log_q, log); m.a1_dev_max_mm = a1.a1_dev_max_mm; m.a1_ok = a1.a1_ok;
        rows{end+1} = [table(string(c.id), string(cid), 'VariableNames', {'case', 'controller'}), struct2table(m)]; %#ok<AGROW>
        if any(strcmp(animate, [c.id ':' cid]))
            bbp_animate(log, p, sprintf('%s %s - %s (MATLAB)', upper(gate), c.id, cid), ...
                fullfile(out, sprintf('%s__%s_matlab.mp4', c.id, strrep(cid, '+', 'p'))));
        end
    end
end
T = vertcat(rows{:});
writetable(T, fullfile(out, 'metrics_matlab.csv'));
disp(T(:, {'case', 'controller', 'failed', 'a1_ok', 'a1_dev_max_mm', 'rmse_mm', 'peak_err_mm', 'settle_s', 'overshoot_pct', 'tilt_rms_deg', 'terminal_mm'}));
end
