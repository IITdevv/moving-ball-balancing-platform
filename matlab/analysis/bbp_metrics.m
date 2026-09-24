function m = bbp_metrics(log, ctrl, info, p, kind, t_eval_start, t_step)
%BBP_METRICS Engineering metrics (mirror of python bbp/metrics.py).
t = log.t; ex = log.x - log.x_ref; ey = log.y - log.y_ref; er = hypot(ex, ey);
if strcmp(kind, 'step'), t0 = t_step; else, t0 = t_eval_start; end
w = t >= t0 - 1e-12;
m.failed = info.failed; m.fail_reason = string(info.fail_reason);
m.eps_rot_rms = info.eps_rot_rms; m.eps_rot_max = info.eps_rot_max;
m.n_contact_min = info.n_contact_min; m.mu_req_max = info.mu_req_max;
m.impulse_sep_mm_s = 1e3*info.impulse_sep_max;   % first-order-servo diagnostic
m.rmse_mm = 1e3*sqrt(mean(er(w).^2));
m.rmse_x_mm = 1e3*sqrt(mean(ex(w).^2)); m.rmse_y_mm = 1e3*sqrt(mean(ey(w).^2));
m.peak_err_mm = 1e3*max(er(w));
if any(strcmp(kind, {'reg', 'step'}))
    i0 = find(w, 1); e0v = [ex(i0), ey(i0)]; e0 = hypot(e0v(1), e0v(2));
    band = max(0.002, 0.02*e0);
    outside = find(w & er > band);
    if er(end) <= band && ~info.failed
        if isempty(outside), m.settle_s = 0; else, m.settle_s = t(outside(end)) - t0; end
    else
        m.settle_s = NaN;
    end
    if e0 > 0
        s = (ex(w)*e0v(1) + ey(w)*e0v(2))/e0;
        m.overshoot_pct = 100*max(0, -min(s))/e0;
    else
        m.overshoot_pct = NaN;   % no initial error (e.g. moving-base cases start centred): undefined
    end
else
    m.settle_s = NaN; m.overshoot_pct = NaN;
end
tc = ctrl.t; wc = tc >= t0 - 1e-12; u = [ctrl.alpha_cmd(wc), ctrl.beta_cmd(wc)];
Ts = p.sensor.sample_time;
m.tilt_rms_deg = rad2deg(sqrt(mean(sum(u.^2, 2))));
m.tilt_isq = sum(u(:).^2)*Ts;
m.sat_time_s = Ts*sum(any(abs(u) >= p.plate.tilt_limit - 1e-9, 2));
last = t >= t(end) - 0.5;
m.terminal_mm = 1e3*mean(er(last));
nsub = round(Ts/p.simulation.dt_integrator);
xh = [ctrl.x_hat, ctrl.y_hat, ctrl.vx_hat, ctrl.vy_hat];
idx = (0:numel(tc)-1)'*nsub + 1; ok = idx <= height(log);
tru = [log.x(idx(ok)), log.y(idx(ok)), log.vx(idx(ok)), log.vy(idx(ok))];
if all(isfinite(xh(:)))
    d = xh(ok, :) - tru;
    m.est_pos_rmse_mm = 1e3*sqrt(mean(sum(d(:, 1:2).^2, 2)));
    m.est_vel_rmse_mms = 1e3*sqrt(mean(sum(d(:, 3:4).^2, 2)));
else
    m.est_pos_rmse_mm = NaN; m.est_vel_rmse_mms = NaN;
end
end
