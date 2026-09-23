function d = bbp_lqr_design(p, integral)
%BBP_LQR_DESIGN Bryson-rule discrete LQR (or LQI) on the ideal 4-state model discretised at Ts.
if nargin < 2, integral = false; end
Ts = p.sensor.sample_time;
[A, B, C, ~, E] = bbp_linear_model(p);
[Ad, Bd] = bbp_c2d(A, B, E, Ts);
Q = diag([1/p.lqr.x_max^2*[1 1], 1/p.lqr.v_max^2*[1 1]]);
R = diag(1/p.lqr.u_max^2*[1 1]);
if integral
    Ad = [Ad, zeros(4, 2); Ts*C, eye(2)];
    Bd = [Bd; zeros(2)];
    Q = blkdiag(Q, eye(2)/p.lqi.xi_max^2);
end
P = idare(Ad, Bd, Q, R);
d.K = (R + Bd'*P*Bd) \ (Bd'*P*Ad);
d.P = P; d.Ad = Ad; d.Bd = Bd; d.Q = Q; d.R = R;
d.eig = eig(Ad - Bd*d.K);
end
