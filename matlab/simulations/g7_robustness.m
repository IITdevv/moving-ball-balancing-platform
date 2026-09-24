function g7_robustness()
%G7_ROBUSTNESS Toolbox loop analysis (sigma, allmargin) + nonlinear one-at-a-time robustness grid.
root = setup_paths(); p = load_params();
R = jsondecode(fileread(fullfile(root, 'config', 'robustness_g7.json')));
out = fullfile(root, 'results', 'g7'); if ~exist(out, 'dir'), mkdir(out); end
Ts = p.sensor.sample_time;
rows = {};
for ci = 1:numel(R.lti.controllers)
    cid = R.lti.controllers{ci};
    Kc = bbp_controller_ss(cid, p);
    sweeps = {'latency', R.lti.latency; 'tau', R.lti.tau};
    for s = 1:2
        vals = sweeps{s, 2};
        for v = vals(:)'
            if strcmp(sweeps{s, 1}, 'tau'), pt = load_params({'actuator.tau', v}); P = bbp_plant_ss(pt, 0);
            else, P = bbp_plant_ss(p, v); end
            L = -Kc*P;                                   % loop broken at the plant input (u -> u)
            CL = feedback(ss(eye(2), 'Ts', Ts), L);      % S_i = (I + L)^-1
            rho = max(abs(eig(CL)));
            w = logspace(-1, log10(pi/Ts), 2000);
            sS = sigma(CL, w); sT = sigma(eye(2) - CL, w);
            % per-axis loop (decoupled). minreal removes the other axis's uncontrollable/unobservable
            % open-loop integrator modes, which otherwise make allmargin misjudge stability.
            m = allmargin(minreal(L(1, 1), [], false));
            % gain margins INDEPENDENTLY by bisection on the closed-loop spectral radius under loop-gain scaling
            if rho < 1, [gm_up, gm_dn] = gain_margins_by_eig(Kc, P); else, gm_up = NaN; gm_dn = NaN; end   % unstable: no margins
            [wgc, ig] = max(m.PMFrequency); if isempty(wgc), pm = NaN; wgc = NaN; else, pm = m.PhaseMargin(ig); end
            rows{end+1} = table(string(cid), string(sweeps{s, 1}), v, rho, rho < 1, max(sS(1, :)), max(sT(1, :)), ...
                gm_up, gm_dn, pm, wgc, deg2rad(pm)/wgc, 'VariableNames', {'controller', 'sweep', 'value', ...
                'spectral_radius', 'stable', 'Ms', 'Mt', 'gm_up_db', 'gm_down_db', 'pm_deg', 'w_gc', 'dm_s'}); %#ok<AGROW>
        end
    end
end
T = vertcat(rows{:}); writetable(T, fullfile(out, 'lti_matlab.csv')); disp(T);
% nonlinear grid
S = jsondecode(fileread(fullfile(root, 'config', 'scenarios_ctrl.json')));
cases = S.cases; if ~iscell(cases), cases = num2cell(cases); end
conds = R.conditions; if ~iscell(conds), conds = num2cell(conds); end
rows = {};
for k = 1:numel(conds)
    cd_ = conds{k};
    ov = {};
    if ~isempty(cd_.overrides)
        o = cd_.overrides; if ~iscell(o), o = num2cell(o, 2); end
        for j = 1:numel(o), e = o{j}; if ~iscell(e), e = num2cell(e); end; ov = [ov, {e{1}, e{2}}]; end %#ok<AGROW>
    end
    pt = load_params(ov);
    % design-side overrides: limits the real designer knows (e.g. the actual tilt stop); gains unchanged
    dv = {};
    if isfield(cd_, 'design_overrides') && ~isempty(cd_.design_overrides)
        o = cd_.design_overrides; if ~iscell(o), o = num2cell(o, 2); end
        for j = 1:numel(o), e = o{j}; if ~iscell(e), e = num2cell(e); end; dv = [dv, {e{1}, e{2}}]; end %#ok<AGROW>
    end
    pd_ = load_params(dv);
    acg = 1.0; if isfield(cd_, 'ac_gain'), acg = cd_.ac_gain; end
    for c = 1:numel(R.cases)
        cs = cases{cellfun(@(x) strcmp(x.id, R.cases{c}), cases)};
        [prof, ref_fun, z0, ~, drop] = bbp_scenario(S, cs, p, false);
        [~, ~, ~, noise] = bbp_scenario(S, cs, pt, true);
        for q = 1:numel(R.controllers)
            cid = R.controllers{q};
            [log, clog, info] = bbp_simulate(pt, bbp_make_controller(cid, pd_), prof, cs.T, z0, ...
                struct('ref_fun', ref_fun, 'noise', noise, 'drop', drop, 'variant', 'full', 'ac_gain', acg));
            writetable(log, fullfile(out, sprintf('%s__%s__%s_matlab.csv', cd_.id, cs.id, strrep(cid, '+', 'p'))));
            m = bbp_metrics(log, clog, info, pt, cs.kind, 0, NaN);
            rows{end+1} = [table(string(cd_.id), string(cs.id), string(cid), 'VariableNames', {'condition', 'case', 'controller'}), struct2table(m)]; %#ok<AGROW>
        end
    end
end
T = vertcat(rows{:}); writetable(T, fullfile(out, 'robust_matlab.csv'));
fprintf('G7 grid: %d runs, %d failures\n', height(T), sum(T.failed));
end

function [gm_up, gm_dn] = gain_margins_by_eig(Kc, P)
%GAIN_MARGINS_BY_EIG Stability interval of the loop gain k (u = k*Kc*y) from closed-loop eigenvalues [dB].
rho = @(k) max(abs(eig(feedback(P, k*Kc, +1))));   % u = k*Kc*y: Kc already carries the minus sign
kg = logspace(-2, 3, 3001);
st = arrayfun(@(k) rho(k) < 1, kg);
i1 = find(abs(kg - 1) == min(abs(kg - 1)), 1);
assert(st(i1), 'nominal loop must be stable');
iu = find(~st(i1:end), 1) + i1 - 1; id = find(~st(1:i1), 1, 'last');
if isempty(iu), gm_up = Inf; else, gm_up = 20*log10(bisect(rho, kg(iu-1), kg(iu))); end
if isempty(id), gm_dn = -Inf; else, gm_dn = 20*log10(bisect(rho, kg(id+1), kg(id))); end
end

function k = bisect(rho, k_stable, k_unstable)
for it = 1:60
    km = sqrt(k_stable*k_unstable);
    if rho(km) < 1, k_stable = km; else, k_unstable = km; end
end
k = sqrt(k_stable*k_unstable);
end
