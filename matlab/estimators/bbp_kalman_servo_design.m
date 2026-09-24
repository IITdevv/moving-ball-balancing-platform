function d = bbp_kalman_servo_design(p)
%BBP_KALMAN_SERVO_DESIGN 6-state steady-state Kalman filter (servo states driven by the known command).
Ts = p.sensor.sample_time;
[A6, B6, C6, ~, E6] = bbp_linear_servo_model(p);
[Ad, Bd, Ed] = bbp_c2d(A6, B6, E6, Ts);
G = [Ts^2/2*eye(2); Ts*eye(2); zeros(2)];
% Discrete white-noise-acceleration model: acceleration constant over each sample, std sigma_a
% (not the continuous white-noise form q*[Ts^3/3 Ts^2/2; Ts^2/2 Ts]).
Qp = p.kalman.accel_noise_std^2 * (G*G');
Rm = p.sensor.position_noise_std^2 * eye(2);
P = idare(Ad', C6', Qp, Rm);
d.Mk = P*C6' / (C6*P*C6' + Rm);
d.P = P; d.Q_proc = Qp; d.R_meas = Rm; d.Ad = Ad; d.Bd = Bd; d.Ed = Ed; d.C = C6;
d.eig = eig(Ad - Ad*d.Mk*C6);
end
