function tests = test_g5_estimation
%TEST_G5_ESTIMATION G5 tests (mirror of python/tests/test_g5_estimation.py) + toolbox kalman cross-check.
tests = functiontests(localfunctions);
end

function setupOnce(tc)
setup_paths();
tc.TestData.p = load_params();
end

function test_gain_matches_toolbox_kalman(tc)
p = tc.TestData.p; d = bbp_kalman_design(p); Ts = p.sensor.sample_time;
G = [Ts^2/2*eye(2); Ts*eye(2)];
sys = ss(d.Ad, [d.Bd, G], d.C, 0, Ts);
[~, ~, ~, Mt] = kalman(sys, p.kalman.accel_noise_std^2*eye(2), d.R_meas, 0);
tc.verifyEqual(d.Mk, Mt, 'AbsTol', 1e-9*max(abs(Mt(:))));
tc.verifyLessThan(max(abs(d.eig)), 1);
end

function test_velocity_converges_from_initial_error(tc)
p = tc.TestData.p;
[log, ctrl] = bbp_simulate(p, LQRController(p, 'kf'), bbp_stationary(), 3.0, [0.03 0.02 0.10 -0.05], struct('variant', 'ideal'));
v = [log.vx(1:20:end), log.vy(1:20:end)]; v = v(1:height(ctrl), :);
err = hypot(ctrl.vx_hat - v(:,1), ctrl.vy_hat - v(:,2));
tc.verifyEqual(err(1), hypot(0.10, -0.05), 'AbsTol', 1e-15);
tc.verifyLessThan(max(err(ctrl.t >= 0.5)), 0.01*err(1));
end

function test_dropped_frame_is_pure_prediction(tc)
p = tc.TestData.p; e = KalmanEstimator(p);
e.update([0.01; 0], zeros(2,1), 0);
x1 = e.update([0.011; 0], [0.01; 0], 0.2);
x2 = e.update([NaN; NaN], [0.02; -0.01], 0.3);
tc.verifyEqual(x2, e.Ad*x1 + e.Bd*[0.02; -0.01] + e.Ed*0.3, 'AbsTol', 1e-15);
end
