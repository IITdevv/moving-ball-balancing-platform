function [ax, ay, wnd] = bbp_accel_full(q, al, be, ad, bd, add, bdd, ac, p)
%BBP_ACCEL_FULL Rigid-body rolling on a rotating, translating plate (mirror of python model.accel_full).
%   q = [x; y; vx; vy; w_n]; w_n = ball spin about the plate normal relative to the plate.
r = p.ball.radius; c = p.ball.inertia_coeff;
[W, Wd] = bbp_omega(be, ad, bd, add, bdd);
R = bbp_rotation(al, be);
f = R' * [-ac; 0; -p.gravity];
rho = [q(1); q(2); r]; v = [q(3); q(4); 0]; n = [0; 0; 1];
wr = [-q(4)/r; q(3)/r; q(5)];
Wxwr = cross(W, wr);
br = f - cross(Wd, rho) - cross(W, cross(W, rho)) - 2*cross(W, v) - c*r*(cross(Wd, n) + cross(Wxwr, n));
ax = p.gamma*br(1); ay = p.gamma*br(2);
wnd = -Wd(3) - Wxwr(3);
end
