function bbp_plot_timeseries(log, info, p, ttl, path)
%BBP_PLOT_TIMESERIES Four-panel figure from logged states only (mirror of python viz.plot_timeseries).
f = figure('Visible', 'off', 'Position', [0 0 800 900]);
theme(f, 'light');
tl = tiledlayout(f, 4, 1, 'TileSpacing', 'compact');
ax = nexttile(tl); hold(ax, 'on');
plot(ax, log.t, 1e3*log.x, 'Color', [0.12 0.47 0.71], 'DisplayName', 'x (ball, tray frame)');
plot(ax, log.t, 1e3*log.y, 'Color', [0.84 0.15 0.16], 'DisplayName', 'y (ball, tray frame)');
if any(log.x_ref ~= 0) || any(log.y_ref ~= 0)
    plot(ax, log.t, 1e3*log.x_ref, '--', 'Color', [0.12 0.47 0.71], 'DisplayName', 'x_{ref}');
    plot(ax, log.t, 1e3*log.y_ref, '--', 'Color', [0.84 0.15 0.16], 'DisplayName', 'y_{ref}');
end
yline(ax, 1e3*p.rim, 'k:', 'HandleVisibility', 'off'); yline(ax, -1e3*p.rim, 'k:', 'HandleVisibility', 'off');
ylabel(ax, 'position [mm]'); legend(ax, 'Location', 'best', 'FontSize', 7); grid(ax, 'on');
ax = nexttile(tl); hold(ax, 'on');
plot(ax, log.t, rad2deg(log.alpha), 'Color', [0.12 0.47 0.71], 'DisplayName', '\alpha actual');
plot(ax, log.t, rad2deg(log.beta), 'Color', [0.84 0.15 0.16], 'DisplayName', '\beta actual');
plot(ax, log.t, rad2deg(log.alpha_cmd), '--', 'Color', [0.12 0.47 0.71], 'DisplayName', '\alpha cmd');
plot(ax, log.t, rad2deg(log.beta_cmd), '--', 'Color', [0.84 0.15 0.16], 'DisplayName', '\beta cmd');
ylabel(ax, 'tilt [deg]'); legend(ax, 'FontSize', 7, 'NumColumns', 4); grid(ax, 'on');
ax = nexttile(tl); hold(ax, 'on');
plot(ax, log.t, log.Xc, 'k', 'DisplayName', 'X_c [m]');
plot(ax, log.t, log.Vc, 'Color', [0.17 0.63 0.17], 'DisplayName', 'V_c [m/s]');
plot(ax, log.t, log.ac, 'Color', [0.58 0.40 0.74], 'DisplayName', 'a_c [m/s^2]');
ylabel(ax, 'carriage'); legend(ax, 'FontSize', 7, 'NumColumns', 3); grid(ax, 'on');
ax = nexttile(tl); hold(ax, 'on');
if any(isfinite(log.eps_rot))
    plot(ax, log.t, log.eps_rot, 'k', 'DisplayName', 'eps_{rot}');
    title(ax, sprintf('indicator only; run RMS = %.3f m/s^2, tilt authority = %.2f m/s^2', info.eps_rot_rms, info.authority), 'FontSize', 8);
    legend(ax, 'FontSize', 7);
end
ylabel(ax, '[m/s^2]'); xlabel(ax, 't [s]'); grid(ax, 'on');
if info.failed
    st = sprintf('FAILED (%s at t=%.3f s)', info.fail_reason, info.fail_time);
else
    st = 'no failure event';
end
title(tl, {ttl, sprintf('variant=%s, controller=%s, %s', info.variant, info.controller, st)}, ...
    'FontSize', 9, 'Interpreter', 'none');
exportgraphics(f, path, 'Resolution', 150);
close(f);
end
