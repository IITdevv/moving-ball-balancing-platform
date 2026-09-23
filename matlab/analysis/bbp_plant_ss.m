function sys = bbp_plant_ss(p, latency)
%BBP_PLANT_SS ZOH-discretised linear servo plant u -> y with 'latency' samples of output delay.
if nargin < 2, latency = 0; end
Ts = p.sensor.sample_time;
[A6, B6, C6, ~, E6] = bbp_linear_servo_model(p);
[Ad, Bd] = bbp_c2d(A6, B6, E6, Ts);
sys = ss(Ad, Bd, C6, zeros(2), Ts);
if latency > 0, sys = sys * ss(eye(2), 'OutputDelay', 0, 'InputDelay', 0); sys.OutputDelay = latency*[1; 1]; sys = absorbDelay(sys); end
end
