function [log, ctrl, info] = bbp_simulate(p, controller, prof, T, z0, opts)
%BBP_SIMULATE Sampled-data simulation (identical algorithm to python/bbp/simulate.py).
%   p = TRUTH plant parameters. Plant integrated by fixed-step RK4 at p.simulation.dt_integrator;
%   controller every p.sensor.sample_time with ZOH. opts fields (all optional): variant ('servo'|'ideal'),
%   ref_fun, noise (N-by-2), ac_gain, latency, stop_on_failure.
if nargin < 6, opts = struct(); end
variant = getopt(opts, 'variant', 'servo');
ref_fun = getopt(opts, 'ref_fun', @bbp_ref_zero);
ac_gain = getopt(opts, 'ac_gain', 1.0);
L = getopt(opts, 'latency', p.sensor.latency_samples);
stop_on_failure = getopt(opts, 'stop_on_failure', true);

Ts = p.sensor.sample_time; dt = p.simulation.dt_integrator;
nsub = round(Ts/dt);
assert(abs(nsub*dt - Ts) < 1e-12, 'sample time must be an integer multiple of dt');
N = round(T/Ts);
lim = p.plate.tilt_limit;
servo = any(strcmp(variant, {'servo', 'full', 'full2'}));
full = strcmp(variant, 'full'); full2 = strcmp(variant, 'full2');
nz = 4 + 2*servo + full + 3*full2;
z = zeros(nz, 1); z0 = z0(:); m0 = min(numel(z0), nz); z(1:m0) = z0(1:m0);
if full, f = @bbp_f_servo_full; elseif full2, f = @bbp_f_servo2_full; elseif servo, f = @bbp_f_servo; else, f = @bbp_f_ideal; end
cmd_old = zeros(2, 1);
mu_s = p.contact.mu_s_provisional;
Ncon = nan(N*nsub + 1, 1); MUq = nan(N*nsub + 1, 1);
imp_min = 0;   % most negative plate normal-velocity jump under the ball (first-order servo only)

th = (0:2*N*nsub)' * (dt/2);
[Xc_h, Vc_h, ac_h] = bbp_profile_eval(prof, th);
refs = ref_fun((0:N-1)' * Ts);
if size(refs, 2) == 2, refs = [refs, zeros(N, 4)]; end   % [r, r_dot, r_ddot]
noise = getopt(opts, 'noise', zeros(N, 2));
noise = noise(1:N, :);
drop = logical(getopt(opts, 'drop', false(N, 1))); drop = drop(1:N);

nlog = N*nsub + 1;
Z = nan(nlog, nz); U = nan(nlog, 2);
Z(1, :) = z';
C_t = zeros(N, 1); C_y = nan(N, 2); C_u = nan(N, 2); C_ac = nan(N, 1); C_xh = nan(N, 4);
y_buf = zeros(N, 2);
controller.reset();
fail_t = NaN; fail_reason = '';
i = 0; kdone = 0;
for k = 0:N-1
    tk = k*Ts;
    if drop(k+1), y_buf(k+1, :) = NaN; else, y_buf(k+1, :) = z(1:2)' + noise(k+1, :); end   % dropped frame -> NaN
    y_meas = y_buf(max(k-L, 0)+1, :)';
    ac_meas = ac_gain * ac_h(2*i+1);
    pv = 0; if isprop(controller, 'ff_preview'), pv = controller.ff_preview; end
    if pv == 0
        ac_in = ac_meas;
    else
        [~, ~, a_pv] = bbp_profile_eval(prof, tk + pv); ac_in = [ac_meas; ac_gain*a_pv];
    end
    cmd = min(max(controller.step(tk, y_meas, refs(k+1, :)', ac_in), -lim), lim);
    C_t(k+1) = tk; C_y(k+1, :) = y_meas'; C_u(k+1, :) = cmd'; C_ac(k+1) = ac_meas;
    xh = controller.xhat; C_xh(k+1, :) = xh(1:4)';
    kdone = k + 1;
    if full
        imp_min = min(imp_min, bbp_impulse_normal_jump(z, cmd_old, cmd, p));
        jmp = bbp_full_impulse(z, cmd_old, cmd, p);
        z(3:4) = z(3:4) + jmp(1:2); z(7) = z(7) + jmp(3);
        cmd_old = cmd;
    end
    if i == 0
        % t = 0+: state AFTER the first command update (and its velocity jump), checked like any instant
        [Ncon(1), MUq(1)] = bbp_contact_state(z, cmd, ac_h(1), p, variant);
        if Ncon(1) <= 0
            fail_t = 0; fail_reason = 'contact';
        elseif MUq(1) > mu_s
            fail_t = 0; fail_reason = 'slip';
        end
        if stop_on_failure && ~isnan(fail_t), U(1, :) = cmd'; break; end
    end
    for s = 1:nsub
        a0 = ac_h(2*i+1); a1 = ac_h(2*i+2); a2 = ac_h(2*i+3);
        k1 = f(z, cmd, a0, p);
        k2 = f(z + dt/2*k1, cmd, a1, p);
        k3 = f(z + dt/2*k2, cmd, a1, p);
        k4 = f(z + dt*k3, cmd, a2, p);
        z = z + dt/6*(k1 + 2*k2 + 2*k3 + k4);
        U(i+1, :) = cmd';
        i = i + 1;
        Z(i+1, :) = z';
        [Ncon(i+1), MUq(i+1)] = bbp_contact_state(z, cmd, a2, p, variant);
        if isnan(fail_t)
            if max(abs(z(1)), abs(z(2))) >= p.rim
                fail_t = i*dt; fail_reason = 'rim';
            elseif Ncon(i+1) <= 0
                fail_t = i*dt; fail_reason = 'contact';   % model invalid: ball would leave the plate
            elseif MUq(i+1) > mu_s
                fail_t = i*dt; fail_reason = 'slip';      % pure rolling needs more than mu_s
            end
        end
        if stop_on_failure && ~isnan(fail_t), break; end
    end
    if stop_on_failure && ~isnan(fail_t), break; end
end
n = i + 1;
if n > 1, U(n, :) = U(n-1, :); elseif any(isnan(U(1, :))), U(1, :) = 0; end
t = (0:n-1)' * dt;
log = table(t, Z(1:n,1), Z(1:n,2), Z(1:n,3), Z(1:n,4), 'VariableNames', {'t','x','y','vx','vy'});
if full || full2, log.w_n = Z(1:n,7); end
if servo
    log.alpha = Z(1:n,5); log.beta = Z(1:n,6);
else
    log.alpha = U(1:n,1); log.beta = U(1:n,2);
end
log.alpha_cmd = U(1:n,1); log.beta_cmd = U(1:n,2);
log.Xc = Xc_h(1:2:2*n); log.Vc = Vc_h(1:2:2*n); log.ac = ac_h(1:2:2*n);
ref_log = ref_fun(t);      % reference at every logged instant (not ZOH-held)
log.x_ref = ref_log(:, 1); log.y_ref = ref_log(:, 2);
kk = 1:kdone;
ctrl = table(C_t(kk), C_y(kk,1), C_y(kk,2), C_u(kk,1), C_u(kk,2), refs(kk,1), refs(kk,2), C_ac(kk), ...
    C_xh(kk,1), C_xh(kk,2), C_xh(kk,3), C_xh(kk,4), 'VariableNames', ...
    {'t','y_x','y_y','alpha_cmd','beta_cmd','x_ref','y_ref','ac_meas','x_hat','y_hat','vx_hat','vy_hat'});
if full2
    log.eps_rot = bbp_rot_validity_from_log(log, p, Z(1:n, 8:9));
elseif servo
    log.eps_rot = bbp_rot_validity_from_log(log, p);
else
    log.eps_rot = nan(n, 1);
end
info = struct('variant', variant, 'controller', controller.name, 'design_model', controller.design_model, ...
    'profile', prof.name, 'failed', ~isnan(fail_t), 'fail_time', fail_t, 'fail_reason', fail_reason, ...
    'eps_rot_max', max(log.eps_rot), 'eps_rot_rms', sqrt(mean(log.eps_rot.^2)), 'authority', bbp_authority(p), ...
    'n_contact_min', min(Ncon(1:n)), 'mu_req_max', min(max(MUq(1:n)), 1e6), 'impulse_sep_max', -imp_min);
log.n_contact = Ncon(1:n); log.mu_req = min(MUq(1:n), 1e6);   % N/m [m/s^2], |F_t|/N (1e6 = no contact)
% eps_rot is an INDICATOR only; the A1 deviation (quasi-static vs full model) is the validity measure
end

function v = getopt(s, name, default)
if isfield(s, name), v = s.(name); else, v = default; end
end
