function sys = bbp_controller_ss(cid, p)
%BBP_CONTROLLER_SS Linear part of an implemented controller, u = Kc(z) y (mirror of python lti.controller_ss).
Ts = p.sensor.sample_time;
parts0 = strsplit(cid, '+'); base = parts0{1};
switch base
    case {'PID', 'LQR-diff'}
        tf_ = p.pid.deriv_filter_tau; a = tf_/(tf_ + Ts);
        if strcmp(base, 'PID')
            g = bbp_pid_gains(p); Kp = g.Kp; Ki = g.Ki; Kd = g.Kd;
        else
            d = bbp_lqr_design(p); Kp = d.K(1,1); Ki = 0; Kd = d.K(1,3);
        end
        A1 = [1 0 0; 0 a -(1-a)/Ts; 0 0 0]; B1 = [Ts; (1-a)/Ts; 1];
        C1 = [-Ki, -Kd*a, Kd*(1-a)/Ts]; D1 = -(Kp + Kd*(1-a)/Ts);
        if strcmp(base, 'LQR-diff'), A1 = A1(2:3, 2:3); B1 = B1(2:3); C1 = C1(2:3); end
        sys = ss(blkdiag(A1, A1), blkdiag(B1, B1), blkdiag(C1, C1), blkdiag(D1, D1), Ts);
    case 'LQRs-kf'
        kf = bbp_kalman_servo_design(p); K = bbp_lqr_servo_design(p).K;
        IMC = eye(6) - kf.Mk*kf.C; Acl = kf.Ad - kf.Bd*K;
        sys = ss(Acl*IMC, Acl*kf.Mk, -K*IMC, -K*kf.Mk, Ts);
    case 'LQR-kf'
        kf = bbp_kalman_design(p); K = bbp_lqr_design(p).K;
        IMC = eye(4) - kf.Mk*kf.C; Acl = kf.Ad - kf.Bd*K;
        sys = ss(Acl*IMC, Acl*kf.Mk, -K*IMC, -K*kf.Mk, Ts);
    case 'LQI-kf'
        kf = bbp_kalman_design(p); K = bbp_lqr_design(p, true).K; Kx = K(:, 1:4); Kxi = K(:, 5:6);
        IMC = eye(4) - kf.Mk*kf.C;
        Ac = [(kf.Ad - kf.Bd*Kx)*IMC, -kf.Bd*Kxi; zeros(2, 4), eye(2)];
        Bc = [(kf.Ad - kf.Bd*Kx)*kf.Mk; Ts*eye(2)];
        sys = ss(Ac, Bc, [-Kx*IMC, -Kxi], -Kx*kf.Mk, Ts);
    otherwise
        error('unknown controller %s', cid);
end
end
