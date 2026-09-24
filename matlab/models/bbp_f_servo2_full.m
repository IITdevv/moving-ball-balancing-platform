function dz = bbp_f_servo2_full(z, cmd, ac, p)
%BBP_F_SERVO2_FULL 9-state sensitivity plant [x;y;vx;vy;alpha;beta;w_n;alpha_dot;beta_dot]:
%   full rolling model + second-order servo (bounded angular acceleration, no impulses).
rate = z(8:9);
thdd = bbp_servo2_accel(z, cmd, p);
[ax, ay, wnd] = bbp_accel_full([z(1:4); z(7)], z(5), z(6), rate(1), rate(2), thdd(1), thdd(2), ac, p);
dz = [z(3); z(4); ax; ay; rate; wnd; thdd];
end
