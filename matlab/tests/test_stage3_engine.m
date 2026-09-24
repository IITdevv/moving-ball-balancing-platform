function tests = test_stage3_engine
%TEST_STAGE3_ENGINE Command shaping bounds/braking and latency (mirror of python Stage 3 tests).
tests = functiontests(localfunctions);
end

function setupOnce(tc)
setup_paths();
tc.TestData.p = load_params();
end

function test_brake_speed_exact(tc)
p = tc.TestData.p; Ts = p.sensor.sample_time; dv = p.command_shaping.accel_max*Ts;
for d = linspace(0, 0.3, 301)
    v = ShapedController.brake_speed(d, dv, Ts); travel = 0; s = v;
    while s > 0, travel = travel + s*Ts; s = s - dv; end
    tc.verifyEqual(travel, d, 'AbsTol', 1e-12);
end
end

function test_shaper_bounds_on_random_targets(tc)
p = tc.TestData.p; Ts = p.sensor.sample_time; c = p.command_shaping;
rng(3); targets = min(max(cumsum(0.05*randn(400, 2)), -0.26), 0.26);
inner = OpenLoopController(@(t, ac) [0; 0]);
s = ShapedController(inner, p); s.reset(); U = zeros(400, 2);
for k = 1:400
    s.inner.fun = @(t, ac) targets(k, :)';
    U(k, :) = s.step(0, [0; 0], [0; 0], 0)';
end
U = [0 0; U]; V = diff(U)/Ts; A = diff([0 0; V])/Ts;
tc.verifyLessThanOrEqual(max(abs(V(:))), c.rate_max + 1e-12);
tc.verifyLessThanOrEqual(max(abs(A(:))), c.accel_max + 1e-9);
tc.verifyLessThanOrEqual(max(abs(U(:))), p.plate.tilt_limit + 1e-15);
end

function test_latency_delays_measurements(tc)
p = tc.TestData.p; nsub = round(p.sensor.sample_time/p.simulation.dt_integrator);
for L = [0 1 3]
    [log, ctrl] = bbp_simulate(p, bbp_make_controller('LQR-kf', p), bbp_stationary(), 1.0, ...
        [0.03 -0.02 0 0 0 0 0], struct('variant', 'full', 'latency', L));
    k = (0:height(ctrl)-1)';
    tc.verifyEqual(ctrl.y_x, log.x(max(k - L, 0)*nsub + 1));
end
end
