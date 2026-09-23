function dz = bbp_f_servo_full(z, cmd, ac, p)
%BBP_F_SERVO_FULL 7-state full model z = [x;y;vx;vy;alpha;beta;w_n] with first-order rate-limited servos.
%   Command-update rate jumps are applied as impulses by the engine (bbp_full_impulse).
th = z(5:6);
lim = p.plate.tilt_limit; tau = p.actuator.tau; rl = p.actuator.rate_limit;
unsat = (min(max(cmd(:), -lim), lim) - th)/tau;
rate = bbp_servo_rates(th, cmd(:), p);
thdd = -rate/tau; thdd(abs(unsat) >= rl) = 0;
[ax, ay, wnd] = bbp_accel_full([z(1:4); z(7)], z(5), z(6), rate(1), rate(2), thdd(1), thdd(2), ac, p);
dz = [z(3); z(4); ax; ay; rate; wnd];
end
