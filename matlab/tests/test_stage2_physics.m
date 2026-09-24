function tests = test_stage2_physics
%TEST_STAGE2_PHYSICS Contact reaction, 2nd-order servo, validity flags (mirror of Python Stage 2 tests).
tests = functiontests(localfunctions);
end

function setupOnce(tc)
setup_paths();
tc.TestData.p = load_params();
end

function test_contact_quasi_static_limit(tc)
p = tc.TestData.p; rng(7);
for i = 1:100
    a = -0.26 + 0.52*rand; b = -0.26 + 0.52*rand; ac = -2 + 4*rand;
    q = [-0.08 + 0.16*rand(2,1); -0.2 + 0.4*rand(2,1); -5 + 10*rand];
    [N, Ft] = bbp_contact_full(q, a, b, 0, 0, 0, 0, ac, p);
    f = bbp_rotation(a, b)' * [-ac; 0; -p.gravity];
    tc.verifyEqual(N, bbp_normal_accel(a, b, ac, p), 'AbsTol', 1e-12);
    tc.verifyEqual(Ft, (p.gamma - 1)*f(1:2), 'AbsTol', 1e-12);
end
end

function test_contact_rotating_plate_matches_python(tc)
% Python reference: model.contact_full(q, 0.15, -0.1, 1.8, -2.2, 40, -35, 1.3, p)
p = tc.TestData.p;
[N, Ft] = bbp_contact_full([0.03; -0.02; 0.12; -0.05; 2.5], 0.15, -0.1, 1.8, -2.2, 40, -35, 1.3, p);
tc.verifyEqual(N, 7.206678229652141, 'AbsTol', 1e-12);
tc.verifyEqual(Ft, [-0.13155366656253936; 0.28451167007711176], 'AbsTol', 1e-12);
end

function test_second_order_servo_step(tc)
p = tc.TestData.p; wn = p.actuator.second_order.wn; c = 0.05;
[log, ~, info] = bbp_simulate(p, OpenLoopController(@(t, ac) [c; 0]), bbp_stationary(), 0.3, zeros(9,1), ...
    struct('variant', 'full2'));
tc.verifyLessThan(max(abs(log.alpha - c*(1 - (1 + wn*log.t).*exp(-wn*log.t)))), 1e-7*c);
tc.verifyEqual(info.impulse_sep_max, 0);
end

function test_slip_flag(tc)
q = load_params({'contact.mu_s_provisional', 0.01});
step = OpenLoopController(@(t, ac) [0.1*(t >= 0.1); 0]);
[~, ~, info] = bbp_simulate(q, step, bbp_stationary(), 1.0, zeros(7,1), struct('variant', 'full'));
tc.verifyTrue(info.failed); tc.verifyEqual(info.fail_reason, 'slip');
[~, ~, info] = bbp_simulate(tc.TestData.p, step, bbp_stationary(), 0.5, zeros(7,1), struct('variant', 'full'));
tc.verifyFalse(info.failed); tc.verifyGreaterThan(info.mu_req_max, 0.02);
end

function test_t0_contact_checked(tc)
q = load_params({'contact.mu_s_provisional', 0.05});
[log, ctrl, info] = bbp_simulate(q, OpenLoopController(@(t, ac) [-0.26; 0]), bbp_stationary(), 1.0, ...
    [0.06 0 0 0 0 0 0], struct('variant', 'full'));
tc.verifyTrue(info.failed); tc.verifyEqual(info.fail_time, 0);
tc.verifyEqual(height(log), 1); tc.verifyEqual(height(ctrl), 1); tc.verifyEqual(log.alpha_cmd(1), -0.26);
tc.verifyGreaterThan(log.mu_req(1), 0.05);
end
