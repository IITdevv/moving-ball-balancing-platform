function dz = bbp_f_servo(z, cmd, ac, p)
%BBP_F_SERVO 6-state derivative, z = [x;y;vx;vy;alpha;beta], cmd = commanded tilts.
[ax, ay] = bbp_accel(z(5), z(6), ac, p);
th_dot = bbp_servo_rates(z(5:6), cmd(:), p);
dz = [z(3); z(4); ax; ay; th_dot];
end
