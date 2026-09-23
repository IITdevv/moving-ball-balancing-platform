function r = verify_simulink()
%VERIFY_SIMULINK Simulink block model vs script engine (servo plant, LQR-kf, S1a noise-free).
root = setup_paths(); p = load_params();
mdl = build_bbp_simulink();
out = sim(mdl);
zs = out.yout{1}.Values; t = zs.Time; Z = squeeze(zs.Data); if size(Z, 1) == 6, Z = Z'; end
log = bbp_simulate(p, bbp_make_controller('LQR-kf', p), bbp_stationary(7), 6.0, [0.04 0.03 0 0 0 0]);
n = min(numel(t), height(log));
assert(max(abs(t(1:n) - log.t(1:n))) < 1e-12, 'time grids differ');
r.max_pos_diff_m = max(abs([log.x(1:n) log.y(1:n)] - Z(1:n, 1:2)), [], 'all');
r.max_tilt_diff_rad = max(abs([log.alpha(1:n) log.beta(1:n)] - Z(1:n, 5:6)), [], 'all');
fprintf('Simulink vs script: max |dpos| = %.3e m, max |dtilt| = %.3e rad over %d steps\n', ...
    r.max_pos_diff_m, r.max_tilt_diff_rad, n);
fid = fopen(fullfile(root, 'results', 'simulink_crosscheck.txt'), 'w');
fprintf(fid, 'Simulink model %s (ode4, 1 ms) vs script engine, LQR-kf, S1a noise-free, servo plant\n', mdl);
fprintf(fid, 'max |position difference| = %.3e m\nmax |tilt difference| = %.3e rad\nsteps = %d\n', ...
    r.max_pos_diff_m, r.max_tilt_diff_rad, n);
fclose(fid);
assert(r.max_pos_diff_m < 1e-9, 'Simulink and script disagree');
end
