function [N, mu] = bbp_contact_state(z, cmd, ac, p, variant)
%BBP_CONTACT_STATE (N/m, mu_required) for a plant state (mirror of python contact_state).
switch variant
    case {'full', 'full2'}
        if strcmp(variant, 'full2')
            rate = z(8:9); thdd = bbp_servo2_accel(z, cmd, p);
        else
            th = z(5:6); lim = p.plate.tilt_limit; tau = p.actuator.tau; rl = p.actuator.rate_limit;
            unsat = (min(max(cmd(:), -lim), lim) - th)/tau;
            rate = bbp_servo_rates(th, cmd(:), p);
            thdd = -rate/tau; thdd(abs(unsat) >= rl) = 0;
        end
        [N, Ft] = bbp_contact_full([z(1:4); z(7)], z(5), z(6), rate(1), rate(2), thdd(1), thdd(2), ac, p);
    otherwise
        if strcmp(variant, 'servo'), tilt = z(5:6); else, tilt = cmd(:); end
        f = bbp_rotation(tilt(1), tilt(2))' * [-ac; 0; -p.gravity];
        N = -f(3); Ft = (p.gamma - 1)*f(1:2);
end
mu = bbp_mu_required(N, Ft);
end
