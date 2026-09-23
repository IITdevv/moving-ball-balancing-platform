function summary = g2_openloop(animate_ids)
%G2_OPENLOOP Run the G2 open-loop cases in config/scenarios_g2.json; save CSV, figures, animations.
if nargin < 1, animate_ids = {'G2d_ff_scurve'}; end
root = setup_paths();
p = load_params();
S = jsondecode(fileread(fullfile(root, 'config', 'scenarios_g2.json')));
out = fullfile(root, 'results', 'g2'); if ~exist(out, 'dir'), mkdir(out); end
cases = S.cases; summary = struct([]);
for n = 1:numel(cases)
    c = cases(n);
    if iscell(cases), c = cases{n}; end
    if strcmp(c.profile.kind, 'stationary')
        prof = bbp_stationary();
    else
        prof = bbp_out_and_back(c.profile.kind, p, 0.40, 0.5, 1.5, 2.0, c.profile.scale);
    end
    if strcmp(c.cmd.type, 'ff')
        ctl = OpenLoopController(@(t, ac) [atan(ac/p.gravity); 0]);
    else
        v = c.cmd.value(:); ton = c.cmd.t_on;
        ctl = OpenLoopController(@(t, ac) v*(t >= ton));
    end
    [log, ~, info] = bbp_simulate(p, ctl, prof, c.T, c.z0(:), struct('variant', c.variant));
    log_q = bbp_simulate(p, ctl, prof, c.T, c.z0(:), struct('variant', 'servo'));
    a1 = bbp_a1_check(log_q, log);
    writetable(log, fullfile(out, [c.id '_matlab.csv']));
    bbp_plot_timeseries(log, info, p, [c.id ': ' c.desc], fullfile(out, [c.id '_matlab.png']));
    row = struct('id', c.id, 'failed', info.failed, 'fail_reason', info.fail_reason, 'fail_time', info.fail_time, ...
        'max_abs_x_mm', 1e3*max(abs(log.x)), 'max_abs_y_mm', 1e3*max(abs(log.y)), ...
        'eps_rot_max', info.eps_rot_max, 'eps_rot_rms', info.eps_rot_rms, ...
        'a1_dev_max_mm', a1.a1_dev_max_mm, 'a1_ok', a1.a1_ok);
    summary = [summary, row]; %#ok<AGROW>
    disp(row);
    if any(strcmp(c.id, animate_ids))
        nf = bbp_animate(log, p, [c.id ' - ' c.desc ' (MATLAB)'], fullfile(out, [c.id '_matlab.mp4']));
        fprintf('  animation: %d frames from logged states\n', nf);
    end
end
fid = fopen(fullfile(out, 'summary_matlab.json'), 'w'); fprintf(fid, '%s', jsonencode(summary, 'PrettyPrint', true)); fclose(fid);
end
