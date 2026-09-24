function out = bbp_ref_circle_derivs(t, radius, period, t_start, t_ramp)
%BBP_REF_CIRCLE_DERIVS Circle reference with ANALYTIC derivatives -> N x 6 [r, r_dot, r_ddot]
%   (mirror of python trajectories.ref_circle_derivs; replaces central differences, Stage 3).
t = t(:); w = 2*pi/period;
s = max(t - t_start, 0); q = min(max(s/t_ramp, 0), 1);
inside = s > 0 & s < t_ramp;
rho = radius*q.*q.*(3 - 2*q);
rho_d = zeros(size(t)); rho_d(inside) = radius*6*q(inside).*(1 - q(inside))/t_ramp;
rho_dd = zeros(size(t)); rho_dd(inside) = radius*(6 - 12*q(inside))/t_ramp^2;
c = cos(w*s); sn = sin(w*s);
wv = w*double(t > t_start);
r = [rho.*c, rho.*sn];
rd = [rho_d.*c - rho.*wv.*sn, rho_d.*sn + rho.*wv.*c];
rdd = [rho_dd.*c - 2*rho_d.*wv.*sn - rho.*wv.^2.*c, rho_dd.*sn + 2*rho_d.*wv.*c - rho.*wv.^2.*sn];
out = [r, rd, rdd];
end
