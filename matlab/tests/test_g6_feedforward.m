function tests = test_g6_feedforward
%TEST_G6_FEEDFORWARD G6 tests (mirror of python/tests/test_g6_feedforward.py).
tests = functiontests(localfunctions);
end

function setupOnce(tc)
setup_paths();
tc.TestData.p = load_params();
end

function test_ff_law_and_preview(tc)
p = tc.TestData.p;
c = bbp_make_controller('PID+FFp', p);
tc.verifyEqual(c.ff_preview, p.actuator.tau + p.sensor.sample_time/2, 'AbsTol', 1e-15);
u = c.step(0, [0; 0], [0; 0], [0.5; 1.0]);
tc.verifyEqual(u, [atan(1.0/p.gravity); 0], 'AbsTol', 1e-15);
c = bbp_make_controller('LQR-kf+FFp', p); c.step(0, [0; 0], [0; 0], [0.5; 1.0]);
tc.verifyEqual(c.ac_prev, 0.5);
log = bbp_simulate(p, bbp_make_controller('LQR-diff+FFp', p), bbp_carriage_profile([5 0 1.2]), 2.0, zeros(4,1), struct('variant', 'ideal'));
tc.verifyLessThan(max(abs(log.x)), 1e-12);
end
