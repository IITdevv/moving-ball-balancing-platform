function export_designs()
%EXPORT_DESIGNS Save controller/estimator designs for the Python cross-check (results/designs).
root = setup_paths(); p = load_params();
out = fullfile(root, 'results', 'designs'); if ~exist(out, 'dir'), mkdir(out); end
g = bbp_pid_gains(p); L = bbp_lqr_design(p, false); I = bbp_lqr_design(p, true); K = bbp_kalman_design(p);
s = struct('source', 'matlab', 'pid_Kp', g.Kp, 'pid_Ki', g.Ki, 'pid_Kd', g.Kd, 'lqr_K', L.K, 'lqr_P', L.P, ...
    'lqr_eig_abs', sort(abs(L.eig)), 'lqi_K', I.K, 'lqi_eig_abs', sort(abs(I.eig)), 'kf_Mk', K.Mk, 'kf_P', K.P, ...
    'kf_eig_abs', sort(abs(K.eig)));
fid = fopen(fullfile(out, 'designs_matlab.json'), 'w'); fprintf(fid, '%s', jsonencode(s, 'PrettyPrint', true)); fclose(fid);
fprintf('LQR K =\n'); disp(L.K); fprintf('LQI K =\n'); disp(I.K); fprintf('KF Mk =\n'); disp(K.Mk);
end
