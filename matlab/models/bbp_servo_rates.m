function rate = bbp_servo_rates(theta, cmd, p)
%BBP_SERVO_RATES First-order servo with rate limit; cmd saturated to the tilt limit.
lim = p.plate.tilt_limit;
cmd = min(max(cmd, -lim), lim);
rate = (cmd - theta) / p.actuator.tau;
rl = p.actuator.rate_limit;
rate = min(max(rate, -rl), rl);
end
