function e = bbp_rot_validity_from_log(log, p, rates)
%BBP_ROT_VALIDITY_FROM_LOG eps_rot from logged servo angles (see python rot_validity_from_log).
%   Angular accelerations: central differences of servo rates over one control period Ts.
if nargin < 3, rates = bbp_servo_rates([log.alpha, log.beta], [log.alpha_cmd, log.beta_cmd], p); end
dt = p.simulation.dt_integrator; Ts = p.sensor.sample_time;
h = round(Ts/dt/2);
n = size(rates, 1); idx = (1:n)';
hi = min(idx + h, n); lo = max(idx - h, 1);
span = max(hi - lo, 1) * dt;
acc = (rates(hi, :) - rates(lo, :)) ./ span;
e = bbp_rot_validity(log.alpha, log.beta, rates(:,1), rates(:,2), acc(:,1), acc(:,2), log.x, log.y, log.vx, log.vy, p);
end
