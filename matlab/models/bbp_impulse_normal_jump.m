function dvn = bbp_impulse_normal_jump(z, cmd_old, cmd_new, p)
%BBP_IMPULSE_NORMAL_JUMP Normal velocity jump of the plate point under the ball at a first-order-servo
%   rate jump [m/s]; negative = plate jumps away (idealisation diagnostic, not physics).
dr = bbp_servo_rates(z(5:6), cmd_new(:), p) - bbp_servo_rates(z(5:6), cmd_old(:), p);
dW = bbp_omega(z(6), dr(1), dr(2), 0, 0);
c = cross(dW, [z(1); z(2); p.ball.radius]);
dvn = c(3);
end
