function tests = test_g4_lqr
%TEST_G4_LQR G4 LQR/LQI tests (mirror of python/tests/test_g4_lqr.py) plus Control System Toolbox cross-check.
tests = functiontests(localfunctions);
end

function setupOnce(tc)
setup_paths();
tc.TestData.p = load_params();
end

function test_gain_matches_toolbox_dlqr_and_is_stable(tc)
p = tc.TestData.p;
for integral = [false true]
    d = bbp_lqr_design(p, integral);
    Kt = dlqr(d.Ad, d.Bd, d.Q, d.R);
    tc.verifyEqual(d.K, Kt, 'AbsTol', 1e-9*max(abs(Kt(:))));   % structural zeros carry ~1e-14 round-off
    tc.verifyLessThan(max(abs(d.eig)), 1);
    tc.verifyTrue(all(eig((d.P + d.P')/2) > 0));
end
end

function test_lqi_removes_constant_disturbance(tc)
p = tc.TestData.p;
prof = bbp_carriage_profile([20 0 0.3]);
log_r = bbp_simulate(p, LQRController(p), prof, 12, zeros(4,1), struct('variant', 'ideal'));
log_i = bbp_simulate(p, LQRController(p, 'diff', true), prof, 12, zeros(4,1), struct('variant', 'ideal'));
d = bbp_lqr_design(p);
x_ss = -p.gamma*0.3/(p.k*d.K(1,1));
tc.verifyEqual(log_r.x(end), x_ss, 'RelTol', 1e-3);
tc.verifyLessThan(abs(log_i.x(end)), 1e-5);
end
