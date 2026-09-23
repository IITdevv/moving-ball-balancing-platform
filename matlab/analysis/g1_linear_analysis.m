function r = g1_linear_analysis()
%G1_LINEAR_ANALYSIS Print the G1 linear-model analysis and export it for the Python cross-check.
root = setup_paths();
p = load_params();
r = bbp_analyze_linear_model(p);
[r.Ad, r.Bd, r.Ed] = bbp_c2d(r.A, r.B, r.E, p.sensor.sample_time);
[r.A6, r.B6, ~, ~, r.E6] = bbp_linear_servo_model(p);
r.eig6 = sort(eig(r.A6));
fprintf('gamma = %.6f, k = %.6f m/s^2/rad\n', p.gamma, p.k);
disp('A ='); disp(r.A); disp('B ='); disp(r.B); disp('E ='); disp(r.E);
fprintf('eig(A) = %s\n', mat2str(r.eig.', 4));
fprintf('rank ctrb = %d, rank obsv = %d, geometric multiplicity of 0 = %d\n', ...
    r.rank_ctrb, r.rank_obsv, r.geometric_mult_zero);
fprintf('eig(A6 servo) = %s\n', mat2str(r.eig6.', 6));
out = struct('source', 'matlab', 'A', r.A, 'B', r.B, 'C', r.C, 'D', r.D, 'E', r.E, ...
    'Ad', r.Ad, 'Bd', r.Bd, 'Ed', r.Ed, 'A6', r.A6, 'B6', r.B6, 'E6', r.E6, ...
    'rank_ctrb', r.rank_ctrb, 'rank_obsv', r.rank_obsv, 'eig6', r.eig6);
fid = fopen(fullfile(root, 'results', 'g1', 'linear_model_matlab.json'), 'w');
fprintf(fid, '%s', jsonencode(out, 'PrettyPrint', true));
fclose(fid);
end
