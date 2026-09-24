function L = bbp_linkage(p, Xc, alpha, beta)
%BBP_LINKAGE Two-servo push-rod linkage + passive centre U-joint (mirror of python mechanism.linkage).
%   Inverse kinematics: servo horn angles that realise plate tilts (alpha, beta) with rigid push-rods.
%   VISUAL/KINEMATIC ONLY: the simulated actuator states are the plate tilts themselves.
a = p.mechanism.attach_radius; lh = p.mechanism.horn_length; lr = p.mechanism.rod_length; h = p.plate.pivot_height;
R = bbp_rotation(alpha, beta);
L.pivot = [Xc; 0; h]; L.R = R;
L.attach_x = L.pivot + R*[a; 0; 0]; L.attach_y = L.pivot + R*[0; a; 0];
L.shaft_x = [Xc + a - lh; 0; h - lr]; L.shaft_y = [Xc; a - lh; h - lr];
[L.theta_x, okx] = solve_horn(L.attach_x - L.shaft_x, [1; 0; 0], lh, lr);
[L.theta_y, oky] = solve_horn(L.attach_y - L.shaft_y, [0; 1; 0], lh, lr);
L.tip_x = L.shaft_x + lh*(cos(L.theta_x)*[1; 0; 0] + sin(L.theta_x)*[0; 0; 1]);
L.tip_y = L.shaft_y + lh*(cos(L.theta_y)*[0; 1; 0] + sin(L.theta_y)*[0; 0; 1]);
L.reachable = okx && oky;
end

function [th, ok] = solve_horn(d, e1, lh, lr)
d1 = d'*e1; d3 = d(3);
K = (lh^2 + d'*d - lr^2)/(2*lh);
rho = hypot(d1, d3); ok = abs(K/rho) <= 1;
c = min(max(K/rho, -1), 1); base = atan2(d3, d1);
cands = mod([base + acos(c), base - acos(c)] + pi, 2*pi) - pi;
[~, i] = min(abs(cands)); th = cands(i);
end
