function tests = test_g2_openloop
%TEST_G2_OPENLOOP G2 open-loop tests (mirror of python/tests/test_g2_openloop.py).
tests = functiontests(localfunctions);
end

function setupOnce(tc)
setup_paths();
tc.TestData.p = load_params();
end

function c = const(a, b)
c = OpenLoopController(@(t, ac) [a; b]);
end

function test_level_centered_ball_stays(tc)
p = tc.TestData.p;
[log, ~, info] = bbp_simulate(p, const(0, 0), bbp_stationary(), 2.0, zeros(4,1), struct('variant', 'ideal'));
tc.verifyEqual(max(abs([log.x; log.y; log.vx; log.vy])), 0);
tc.verifyFalse(info.failed);
end

function test_constant_tilt_closed_form_and_rim(tc)
p = tc.TestData.p; a = deg2rad(2);
[log, ~, info] = bbp_simulate(p, const(a, 0), bbp_stationary(), 5.0, zeros(4,1), struct('variant', 'ideal'));
acc = p.gamma*p.gravity*sin(a);
tc.verifyLessThan(max(abs(log.x - 0.5*acc*log.t.^2)), 1e-12);
t_star = sqrt(2*p.rim/acc);
tc.verifyTrue(info.failed); tc.verifyEqual(info.fail_reason, 'rim');
tc.verifyGreaterThanOrEqual(info.fail_time, t_star);
tc.verifyLessThan(info.fail_time, t_star + p.simulation.dt_integrator + 1e-12);
end

function test_carriage_step_and_exact_feedforward(tc)
p = tc.TestData.p;
prof = bbp_carriage_profile([3 0 0.5]);
log = bbp_simulate(p, const(0, 0), prof, 1.0, zeros(4,1), struct('variant', 'ideal'));
tc.verifyLessThan(max(abs(log.x + 0.5*p.gamma*0.5*log.t.^2)), 1e-12);
prof = bbp_carriage_profile([3 0 1.5]);
ff = OpenLoopController(@(t, ac) [atan(ac/p.gravity); 0]);
log = bbp_simulate(p, ff, prof, 2.0, zeros(4,1), struct('variant', 'ideal'));
tc.verifyLessThan(max(abs([log.x; log.vx])), 1e-12);
end

function test_servo_step_rate_limit_saturation(tc)
p = tc.TestData.p; tau = p.actuator.tau;
log = bbp_simulate(p, const(0.05, -0.03), bbp_stationary(), 0.5, zeros(6,1));
tc.verifyLessThan(max(abs(log.alpha - 0.05*(1 - exp(-log.t/tau)))), 1e-9);
tc.verifyLessThan(max(abs(log.beta + 0.03*(1 - exp(-log.t/tau)))), 1e-9);
fast = load_params({'actuator.tau', 0.01});
log = bbp_simulate(fast, const(1.0, 0), bbp_stationary(), 0.2, zeros(6,1));
early = log.t <= 0.02;
tc.verifyEqual(log.alpha(early), 8*log.t(early), 'AbsTol', 1e-12);
tc.verifyLessThanOrEqual(max(log.alpha), fast.plate.tilt_limit + 1e-12);
end

function test_moving_zero_ac_identical_to_stationary(tc)
p = tc.TestData.p;
z0 = [0.01 -0.02 0.05 0 0 0];
ol = OpenLoopController(@(t, ac) [0.02*sin(3*t); -0.01]);
a = bbp_simulate(p, ol, bbp_stationary(), 1.0, z0);
b = bbp_simulate(p, ol, bbp_carriage_profile([5 0 0], 0.3), 1.0, z0);
tc.verifyEqual(a{:, {'x','y','vx','vy','alpha','beta'}}, b{:, {'x','y','vx','vy','alpha','beta'}});
end

function test_profile_consistency(tc)
p = tc.TestData.p;
for kind = {'trapezoid', 'scurve'}
    prof = bbp_out_and_back(kind{1}, p);
    t = (0:1e-4:prof.duration + 0.5)';
    [X, V, A] = bbp_profile_eval(prof, t);
    tc.verifyLessThan(max(abs(diff(X))), 0.5e-4*1.01);
    tc.verifyLessThanOrEqual(max(abs(diff(V))), 2e-4*1.01);
    tc.verifyLessThanOrEqual(max(abs(V)), p.carriage.v_max + 1e-12);
    tc.verifyLessThanOrEqual(max(abs(A)), p.carriage.a_max + 1e-12);
    tc.verifyLessThan(max(abs(X(1) + cumtrapz(t, V) - X)), 1e-6);
    tc.verifyLessThan(max(abs(cumtrapz(t, A) - V)), 1e-3);
    if strcmp(kind{1}, 'scurve')
        tc.verifyLessThanOrEqual(max(abs(diff(A))), p.carriage.j_max*1e-4*1.01);
    end
end
end

function test_engine_matches_adaptive_ode(tc)
p = tc.TestData.p; Ts = p.sensor.sample_time; lim = p.plate.tilt_limit;
prof = bbp_out_and_back('scurve', p, 0.40, 0.5, 1.5, 2.0, 0.25);
acf = @(t) accel_at(prof, t);
cmdf = @(t) [0.03*sin(2*t) + atan(acf(t)/9.81); 0.02*cos(3*t)];
ol = OpenLoopController(@(t, ac) cmdf(t));
Tend = 3.0;
log = bbp_simulate(p, ol, prof, Tend, zeros(6,1), struct('stop_on_failure', false));
z = zeros(6, 1);
o = odeset('RelTol', 1e-11, 'AbsTol', 1e-13);
for k = 0:round(Tend/Ts)-1
    u = min(max(cmdf(k*Ts), -lim), lim);
    a = k*Ts; b = (k+1)*Ts;
    inner = prof.t0(prof.t0 > a & prof.t0 < b)';
    edges = [a, inner, b];
    for m = 1:numel(edges)-1
        [~, Y] = ode89(@(t, zz) bbp_f_servo(zz, u, acf(t), p), edges(m:m+1), z, o);
        z = Y(end, :)';
    end
end
zl = log{end, {'x','y','vx','vy','alpha','beta'}}';
tc.verifyLessThan(max(abs(zl - z)), 1e-8);
end

function a = accel_at(prof, t)
[~, ~, a] = bbp_profile_eval(prof, t);
end
