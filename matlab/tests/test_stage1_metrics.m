function tests = test_stage1_metrics
%TEST_STAGE1_METRICS bbp_metrics with zero initial error (Stage 1 fix A) and a known overshoot.
tests = functiontests(localfunctions);
end

function setupOnce(tc)
setup_paths();
tc.TestData.p = load_params();
end

function [lg, ct, info] = synth(x)
t = (0:numel(x)-1)'*1e-3; z = zeros(size(t)); k = (1:20:numel(t))';
lg = table(t, x(:), z, z, z, z, z, 'VariableNames', {'t','x','y','vx','vy','x_ref','y_ref'});
ct = table(t(k), 0.01 + z(k), z(k), x(k), z(k), z(k), z(k), 'VariableNames', ...
    {'t','alpha_cmd','beta_cmd','x_hat','y_hat','vx_hat','vy_hat'});
info = struct('failed', false, 'fail_reason', '', 'eps_rot_rms', 0, 'eps_rot_max', 0, ...
    'n_contact_min', 9.81, 'mu_req_max', 0, 'impulse_sep_max', 0);
end

function test_zero_initial_error_gives_nan_overshoot(tc)
p = tc.TestData.p; t = (0:0.001:1)';
x = 0.004*sin(2*pi*t);
[lg, ct, info] = synth(x);
m = bbp_metrics(lg, ct, info, p, 'reg', 0, NaN);
tc.verifyTrue(isnan(m.overshoot_pct));
tc.verifyEqual(m.rmse_mm, 1e3*sqrt(mean(x.^2)), 'RelTol', 1e-12);
tc.verifyEqual(m.peak_err_mm, 1e3*max(abs(x)), 'RelTol', 1e-12);
tc.verifyEqual(m.fail_reason, "");
end

function test_known_overshoot(tc)
p = tc.TestData.p;
x = [0.05*ones(100,1); linspace(0.05, -0.01, 400)'; linspace(-0.01, 0, 501)'];   % 20 % overshoot
[lg, ct, info] = synth(x);
m = bbp_metrics(lg, ct, info, p, 'reg', 0, NaN);
tc.verifyEqual(m.overshoot_pct, 20, 'AbsTol', 1e-9);
end
