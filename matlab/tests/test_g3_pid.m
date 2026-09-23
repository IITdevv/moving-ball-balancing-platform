function tests = test_g3_pid
%TEST_G3_PID G3 PID tests (mirror of python/tests/test_g3_pid.py).
tests = functiontests(localfunctions);
end

function setupOnce(tc)
setup_paths();
tc.TestData.p = load_params();
end

function test_pid_gains_place_poles(tc)
p = tc.TestData.p; g = bbp_pid_gains(p); k = p.k;
r = sort(roots([1, k*g.Kd, k*g.Kp, k*g.Ki]));
wn = p.pid.wn; z = p.pid.zeta;
target = sort([-wn; -z*wn + 1i*wn*sqrt(1-z^2); -z*wn - 1i*wn*sqrt(1-z^2)]);
tc.verifyEqual(r, target, 'AbsTol', 1e-9);
end

function test_small_amplitude_matches_linear_discrete(tc)
p = tc.TestData.p; Ts = p.sensor.sample_time; Tend = 4; N = round(Tend/Ts);
[A, B, ~, ~, E] = bbp_linear_model(p); [Ad, Bd] = bbp_c2d(A, B, E, Ts);
q0 = [1e-3; -0.5e-3; 0; 0];
for cid = {'PID', 'LQR-diff', 'LQI-diff', 'LQR-kf'}
    log = bbp_simulate(p, bbp_make_controller(cid{1}, p), bbp_stationary(), Tend, q0, struct('variant', 'ideal'));
    c = bbp_make_controller(cid{1}, p); c.reset(); q = q0; lin = zeros(N, 4);
    for k = 1:N
        u = min(max(c.step((k-1)*Ts, q(1:2), [0; 0], 0), -p.plate.tilt_limit), p.plate.tilt_limit);
        lin(k, :) = q'; q = Ad*q + Bd*u;
    end
    nl = [log.x, log.y]; nl = nl(1:round(Ts/p.simulation.dt_integrator):end, :); nl = nl(1:N, :);
    tc.verifyLessThan(max(abs(nl - lin(:, 1:2)), [], 'all'), 2e-6, cid{1});
    tc.verifyLessThan(max(abs(nl(end, :))), 1e-4, cid{1});
end
end

function test_decoupled_and_regulates(tc)
p = tc.TestData.p;
log = bbp_simulate(p, PIDController(p), bbp_stationary(), 4.0, [0.04 0 0 0 0 0]);
tc.verifyEqual(max(abs(log.y)), 0); tc.verifyEqual(max(abs(log.beta)), 0);
[log, ~, info] = bbp_simulate(p, PIDController(p), bbp_stationary(), 6.0, [0.04 0.03 0 0 0 0]);
tc.verifyFalse(info.failed);
tc.verifyLessThan(hypot(log.x(end), log.y(end)), 1e-3);
end

function test_anti_windup_saturates_and_recovers(tc)
pa = load_params({'plate.tilt_limit', 0.05});
[~, c, info] = bbp_simulate(pa, PIDController(pa), bbp_stationary(), 8.0, [0.08 0 0 0 0 0]);
tc.verifyGreaterThan(sum(abs(c.alpha_cmd) >= pa.plate.tilt_limit - 1e-12), 0);
tc.verifyFalse(info.failed);
end
