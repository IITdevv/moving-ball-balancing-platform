function d = bbp_kalman_design(p)
%BBP_KALMAN_DESIGN Steady-state current-estimator Kalman gain (see python kalman_design).
Ts = p.sensor.sample_time;
[A, B, C, ~, E] = bbp_linear_model(p);
[Ad, Bd, Ed] = bbp_c2d(A, B, E, Ts);
G = [Ts^2/2*eye(2); Ts*eye(2)];
% Discrete white-noise-acceleration model: acceleration constant over each sample, std sigma_a
% (not the continuous white-noise form q*[Ts^3/3 Ts^2/2; Ts^2/2 Ts]).
Qp = p.kalman.accel_noise_std^2 * (G*G');
Rm = p.sensor.position_noise_std^2 * eye(2);
P = idare(Ad', C', Qp, Rm);
d.Mk = P*C' / (C*P*C' + Rm);
d.P = P; d.Q_proc = Qp; d.R_meas = Rm; d.Ad = Ad; d.Bd = Bd; d.Ed = Ed; d.C = C;
d.eig = eig(Ad - Ad*d.Mk*C);
end
