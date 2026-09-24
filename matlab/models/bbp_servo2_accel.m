function acc = bbp_servo2_accel(z, cmd, p)
%BBP_SERVO2_ACCEL Second-order servo (sensitivity variant): th'' = wn^2 (sat(cmd) - th) - 2 zeta wn th'.
%   Rate limit: acceleration set to 0 while |th'| >= rate_limit and pushing further.
wn = p.actuator.second_order.wn; zeta = p.actuator.second_order.zeta;
lim = p.plate.tilt_limit; rl = p.actuator.rate_limit;
th = z(5:6); rate = z(8:9);
acc = wn^2*(min(max(cmd(:), -lim), lim) - th) - 2*zeta*wn*rate;
acc(abs(rate) >= rl & acc.*sign(rate) > 0) = 0;
end
