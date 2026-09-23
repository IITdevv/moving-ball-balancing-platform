function g = bbp_pid_gains(p)
%BBP_PID_GAINS Analytic pole placement on k/s^2: (s+p)(s^2+2 zeta wn s+wn^2).
wn = p.pid.wn; z = p.pid.zeta; pp = p.pid.p_factor*wn; k = p.k;
g.Kp = (wn^2 + 2*z*wn*pp)/k;
g.Ki = pp*wn^2/k;
g.Kd = (2*z*wn + pp)/k;
end
