function tests = test_g1_model
%TEST_G1_MODEL G1 model tests (mirror of python/tests/test_g1_model.py).
tests = functiontests(localfunctions);
end

function setupOnce(tc)
setup_paths();
tc.TestData.p = load_params();
end

function test_derived_parameters(tc)
p = tc.TestData.p;
tc.verifyEqual(p.gamma, 5/7, 'AbsTol', 1e-15);
tc.verifyEqual(p.k, 5/7*9.81, 'AbsTol', 1e-12);
tc.verifyEqual(p.rim, 0.0875, 'AbsTol', 1e-15);
end

function test_rotation_is_proper_and_signs(tc)
ab = [0.1 -0.2; -0.25 0.25; 0 0];
for i = 1:size(ab, 1)
    R = bbp_rotation(ab(i,1), ab(i,2));
    tc.verifyEqual(R'*R, eye(3), 'AbsTol', 1e-14);
    tc.verifyEqual(det(R), 1, 'AbsTol', 1e-14);
end
R = bbp_rotation(0.1, 0); tc.verifyLessThan(R(3,1), 0);
R = bbp_rotation(0, 0.1); tc.verifyLessThan(R(3,2), 0);
end

function test_accel_equals_projected_specific_force(tc)
p = tc.TestData.p;
rng(0);
for i = 1:200
    ab = -0.3 + 0.6*rand(1, 2); ac = -3 + 6*rand;
    R = bbp_rotation(ab(1), ab(2));
    f = [-ac; 0; -p.gravity];
    [ax, ay] = bbp_accel(ab(1), ab(2), ac, p);
    tc.verifyEqual(ax, p.gamma * f' * R(:,1), 'AbsTol', 1e-13);
    tc.verifyEqual(ay, p.gamma * f' * R(:,2), 'AbsTol', 1e-13);
    tc.verifyEqual(bbp_normal_accel(ab(1), ab(2), ac, p), -f' * R(:,3), 'AbsTol', 1e-13);
end
end

function test_S0_equilibrium_and_downhill(tc)
p = tc.TestData.p;
tc.verifyEqual(bbp_f_ideal(zeros(4,1), [0;0], 0, p), zeros(4,1));
tc.verifyEqual(bbp_f_servo(zeros(6,1), [0;0], 0, p), zeros(6,1));
d = bbp_f_ideal(zeros(4,1), [0.05; 0], 0, p); tc.verifyGreaterThan(d(3), 0);
d = bbp_f_ideal(zeros(4,1), [-0.05; 0], 0, p); tc.verifyLessThan(d(3), 0);
d = bbp_f_ideal(zeros(4,1), [0; 0.05], 0, p); tc.verifyGreaterThan(d(4), 0);
end

function test_carriage_acceleration_and_feedforward(tc)
p = tc.TestData.p;
d = bbp_f_ideal(zeros(4,1), [0;0], 1.0, p);
tc.verifyEqual(d(3), -p.gamma, 'AbsTol', 1e-15);
tc.verifyEqual(d(4), 0);
ac = 1.5;
[ax, ~] = bbp_accel(atan(ac/p.gravity), 0, ac, p);
tc.verifyEqual(ax, 0, 'AbsTol', 1e-14);
end

function test_limiting_inertia_cases(tc)
hollow = load_params({'ball.inertia_coeff', 2/3});
tc.verifyEqual(hollow.gamma, 0.6, 'AbsTol', 1e-15);
slider = load_params({'ball.inertia_coeff', 0});
[ax, ~] = bbp_accel(0.1, 0, 0, slider);
tc.verifyEqual(ax, 9.81*sin(0.1), 'AbsTol', 1e-14);
end

function test_linearisation_matches_finite_differences(tc)
p = tc.TestData.p; h = 1e-6;
[A, B, ~, ~, E] = bbp_linear_model(p);
f = @(q, u, d) bbp_f_ideal(q, u, d, p);
I4 = eye(4); I2 = eye(2);
Afd = zeros(4); Bfd = zeros(4, 2);
for j = 1:4, Afd(:,j) = (f(h*I4(:,j), [0;0], 0) - f(-h*I4(:,j), [0;0], 0)) / (2*h); end
for j = 1:2, Bfd(:,j) = (f(zeros(4,1), h*I2(:,j), 0) - f(zeros(4,1), -h*I2(:,j), 0)) / (2*h); end
Efd = (f(zeros(4,1), [0;0], h) - f(zeros(4,1), [0;0], -h)) / (2*h);
tc.verifyEqual(A, Afd, 'AbsTol', 1e-8);
tc.verifyEqual(B, Bfd, 'AbsTol', 1e-7);
tc.verifyEqual(E, Efd, 'AbsTol', 1e-8);
[A6, B6] = bbp_linear_servo_model(p); h = 1e-7; I6 = eye(6);
g = @(z, c) bbp_f_servo(z, c, 0, p);
A6fd = zeros(6); B6fd = zeros(6, 2);
for j = 1:6, A6fd(:,j) = (g(h*I6(:,j), [0;0]) - g(-h*I6(:,j), [0;0])) / (2*h); end
for j = 1:2, B6fd(:,j) = (g(zeros(6,1), h*I2(:,j)) - g(zeros(6,1), -h*I2(:,j))) / (2*h); end
tc.verifyEqual(A6, A6fd, 'AbsTol', 1e-6);
tc.verifyEqual(B6, B6fd, 'AbsTol', 1e-6);
end

function test_structural_analysis(tc)
r = bbp_analyze_linear_model(tc.TestData.p);
tc.verifyEqual(r.rank_ctrb, 4);
tc.verifyEqual(r.rank_obsv, 4);
tc.verifyEqual(r.eig, zeros(4,1), 'AbsTol', 1e-15);
tc.verifyEqual(r.geometric_mult_zero, 2);
tc.verifyTrue(r.disturbance_matched);
end

function test_discretisation_closed_form(tc)
p = tc.TestData.p; Ts = 0.02;
[A, B, ~, ~, E] = bbp_linear_model(p);
[Ad, Bd, Ed] = bbp_c2d(A, B, E, Ts);
tc.verifyEqual(Ad, [eye(2), Ts*eye(2); zeros(2), eye(2)], 'AbsTol', 1e-14);
tc.verifyEqual(Bd, p.k*[Ts^2/2*eye(2); Ts*eye(2)], 'AbsTol', 1e-14);
tc.verifyEqual(Ed, -p.gamma*[Ts^2/2; 0; Ts; 0], 'AbsTol', 1e-15);
sysd = c2d(ss(A, [B E], eye(4), 0), Ts, 'zoh');   % toolbox cross-check
tc.verifyEqual(sysd.B, [Bd Ed], 'AbsTol', 1e-14);
end

function test_contact_within_limits(tc)
p = tc.TestData.p; L = p.plate.tilt_limit; am = p.carriage.a_max;
worst = inf;
for a = [-L L], for b = [-L L], for ac = [-am am]
    worst = min(worst, bbp_normal_accel(a, b, ac, p));
end, end, end
tc.verifyGreaterThan(worst, 8.6);
end

function test_rot_validity_closed_forms(tc)
p = tc.TestData.p; w = 2.0; x = 0.05; vx = 0.3;
tc.verifyEqual(bbp_rot_validity(0, 0, w, 0, 0, 0, x, 0, vx, 0, p), w^2*x, 'RelTol', 1e-12);
tc.verifyEqual(bbp_rot_validity(0, 0, 0, 0, 10, 0, 0, 0, 0, 0, p), 10*p.ball.radius, 'RelTol', 1e-12);
tc.verifyEqual(bbp_rot_validity(0, 0, 0, w, 0, 0, 0, 0, 0, vx, p), 0, 'AbsTol', 1e-15);
end

function test_full_model_limits(tc)
p = tc.TestData.p;
rng(5);
for i = 1:50
    q = [0.03*randn(2,1); 0.1*randn(2,1); 3*randn];
    a = -0.25 + 0.5*rand; b = -0.25 + 0.5*rand; ac = -2 + 4*rand;
    [ax, ay, wnd] = bbp_accel_full(q, a, b, 0, 0, 0, 0, ac, p);
    [qx, qy] = bbp_accel(a, b, ac, p);
    tc.verifyEqual([ax ay wnd], [qx qy 0], 'AbsTol', 1e-14);
end
w = 1.5; x = 0.04; a = 0.1;
ax = bbp_accel_full([x; 0; 0.2; 0; 0], a, 0, w, 0, 0, 0, 0, p);
tc.verifyEqual(ax, p.gamma*(p.gravity*sin(a) + w^2*x), 'RelTol', 1e-12);          % ball-and-beam
ax = bbp_accel_full(zeros(5,1), 0, 0, 0, 0, 10, 0, 0, p);
tc.verifyEqual(ax, -10*p.ball.radius, 'RelTol', 1e-12);                           % spin-up, factor 1
j = bbp_full_impulse([0.03; -0.01; 0; 0; 0; 0; 0], [0; 0], [0.04; 0], p);
tc.verifyEqual(j(1), -0.04/p.actuator.tau*p.ball.radius, 'RelTol', 1e-12);
end

function test_linkage_inverse_kinematics(tc)
p = tc.TestData.p;
L = bbp_linkage(p, 0.1, 0, 0);
tc.verifyEqual([L.theta_x L.theta_y], [0 0], 'AbsTol', 1e-12);
lim = p.plate.tilt_limit;
for a = linspace(-lim, lim, 7)
    for b = linspace(-lim, lim, 7)
        L = bbp_linkage(p, -0.2, a, b);
        tc.verifyTrue(L.reachable);
        tc.verifyEqual(norm(L.tip_x - L.attach_x), p.mechanism.rod_length, 'AbsTol', 1e-12);
        tc.verifyEqual(norm(L.tip_y - L.attach_y), p.mechanism.rod_length, 'AbsTol', 1e-12);
    end
end
L = bbp_linkage(p, 0, 0.1, 0); tc.verifyLessThan(L.theta_x, 0);
Lp = bbp_linkage(p, 0.3, 0.2, -0.15);                    % cross-language reference value (python)
tc.verifyEqual(rad2deg([Lp.theta_x Lp.theta_y]), [-28.767178 20.925388], 'AbsTol', 1e-5);
end
