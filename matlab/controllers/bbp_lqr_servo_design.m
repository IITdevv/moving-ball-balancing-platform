function d = bbp_lqr_servo_design(p)
%BBP_LQR_SERVO_DESIGN G7 mitigation: LQR on the 6-state servo-augmented model (tilt states unweighted).
Ts = p.sensor.sample_time;
[A6, B6, ~, ~, E6] = bbp_linear_servo_model(p);
[Ad, Bd] = bbp_c2d(A6, B6, E6, Ts);
Q = diag([1/p.lqr.x_max^2*[1 1], 1/p.lqr.v_max^2*[1 1], 0 0]);
R = diag(1/p.lqr.u_max^2*[1 1]);
P = idare(Ad, Bd, Q, R);
d.K = (R + Bd'*P*Bd) \ (Bd'*P*Ad);
d.P = P; d.Ad = Ad; d.Bd = Bd; d.Q = Q; d.R = R; d.eig = eig(Ad - Bd*d.K);
end
