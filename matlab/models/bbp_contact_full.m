function [N, Ft] = bbp_contact_full(q, al, be, ad, bd, add, bdd, ac, p)
%BBP_CONTACT_FULL Contact reaction per unit ball mass from the full model (mirror of python contact_full).
%   F_c/m = rho'' + W' x rho + W x (W x rho) + 2 W x v - f (tray frame, rho''_n = 0).
%   Returns N/m (<= 0: contact lost) and the tangential part F_t/m (2x1).
r = p.ball.radius;
[W, Wd] = bbp_omega(be, ad, bd, add, bdd);
f = bbp_rotation(al, be)' * [-ac; 0; -p.gravity];
rho = [q(1); q(2); r]; v = [q(3); q(4); 0];
[ax, ay] = bbp_accel_full(q, al, be, ad, bd, add, bdd, ac, p);
spec = [ax; ay; 0] + cross(Wd, rho) + cross(W, cross(W, rho)) + 2*cross(W, v) - f;
N = spec(3); Ft = spec(1:2);
end
