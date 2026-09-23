function dq = bbp_f_ideal(q, u, ac, p)
%BBP_F_IDEAL 4-state derivative, q = [x;y;vx;vy], u = actual tilts [alpha;beta].
[ax, ay] = bbp_accel(u(1), u(2), ac, p);
dq = [q(3); q(4); ax; ay];
end
