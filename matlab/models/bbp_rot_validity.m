function e = bbp_rot_validity(al, be, ad, bd, add, bdd, x, y, vx, vy, p)
%BBP_ROT_VALIDITY In-plane magnitude of frame accelerations neglected by the quasi-static model.
%   Tray-frame components (docs section 6): Omega = (-b', a' cos b, a' sin b),
%   Omega' = (-b'', a'' cos b - a' b' sin b, a'' sin b + a' b' cos b), rho = (x, y, r), v = (vx, vy, 0);
%   e = -Omega' x rho - Omega x (Omega x rho) - 2 Omega x v; returns |(e_x, e_y)|.
cb = cos(be); sb = sin(be);
W = [-bd, ad.*cb, ad.*sb];
Wd = [-bdd, add.*cb - ad.*bd.*sb, add.*sb + ad.*bd.*cb];
rho = [x, y, p.ball.radius*ones(size(x))];
v = [vx, vy, zeros(size(vx))];
E = -cross(Wd, rho, 2) - cross(W, cross(W, rho, 2), 2) - 2*cross(W, v, 2);
e = hypot(E(:,1), E(:,2));
end
