function controller_crosscheck()
%CONTROLLER_CROSSCHECK Function-level controller outputs for the MATLAB/Python comparison (Stage 3).
%   Mirror of python/scripts/controller_crosscheck.py: identical synthetic sequences, all variants.
root = setup_paths(); p = load_params();
cfg = jsondecode(fileread(fullfile(root, 'config', 'stage3_controllers.json')));
S = jsondecode(fileread(fullfile(root, 'config', 'scenarios_ctrl.json')));
out = fullfile(root, 'results', 'stage3', 'controllers'); if ~exist(out, 'dir'), mkdir(out); end
% inputs written by python/scripts/controller_crosscheck.py (identical for both languages)
I = readtable(fullfile(out, 'inputs.csv'));
N = height(I); assert(N == cfg.N, 'inputs.csv length differs from config');
t = I.t; y = [I.y1, I.y2]; ref = [I.r1, I.r2, I.rd1, I.rd2, I.rdd1, I.rdd2]; acs = I.ac; acp = I.ac_pv;
ids = cfg.controllers;
for i = 1:numel(ids)
    c = bbp_make_controller(ids{i}, p); c.reset();
    pv = 0; if isprop(c, 'ff_preview'), pv = c.ff_preview; end
    R = zeros(N, 7);
    for j = 1:N
        if pv == 0, ac_in = acs(j); else, ac_in = [acs(j); acp(j)]; end
        u = c.step(t(j), y(j, :)', ref(j, :)', ac_in);
        xh = c.xhat;
        R(j, :) = [t(j), u(:)', xh(1:4)'];
    end
    writetable(array2table(R, 'VariableNames', {'t','u1','u2','xh1','xh2','xh3','xh4'}), ...
        fullfile(out, [strrep(ids{i}, '+', 'p') '_matlab.csv']));
end
fprintf('controller_crosscheck: wrote %d controllers x %d samples\n', numel(ids), N);
end
