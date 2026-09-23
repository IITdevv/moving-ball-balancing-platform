classdef PIDController < handle
    %PIDCONTROLLER u = -(Kp e + Ki int(e) + Kd (v_f - r_dot)) + r_ddot/k + u_ff, e = y - r.
    properties
        name
        design_model = 'ideal 4-state (per-axis k/s^2), analytic pole placement'
        p; ff; ff_preview = 0; g; lim; Ts; vel
        I = zeros(2, 1)
        xhat = nan(4, 1)
    end
    methods
        function obj = PIDController(p, ff)
            if nargin < 2, ff = false; end
            obj.p = p; obj.ff = ~isequal(ff, false); obj.ff_preview = bbp_ff_preview_time(p, ff); obj.g = bbp_pid_gains(p);
            obj.lim = p.plate.tilt_limit; obj.Ts = p.sensor.sample_time;
            obj.vel = DiffVelocity(p);
            obj.name = ['PID' ff_suffix(ff)];
        end
        function reset(obj)
            obj.vel.reset(); obj.I = zeros(2, 1); obj.xhat = nan(4, 1);
        end
        function u = step(obj, ~, y, ref, ac)
            [r, rd, u_ref] = bbp_split_ref(ref, obj.p);
            obj.xhat = obj.vel.update(y(:), [], []);
            e = obj.xhat(1:2) - r;          % == y - r for a valid frame
            [~, ac_ff] = bbp_split_ac(ac);
            u_unsat = -(obj.g.Kp*e + obj.g.Ki*obj.I + obj.g.Kd*(obj.xhat(3:4) - rd)) + u_ref + bbp_ff(obj.p, obj.ff, ac_ff);
            u = min(max(u_unsat, -obj.lim), obj.lim);
            obj.I = obj.I + obj.Ts*e.*bbp_integrate_mask(u_unsat, obj.lim, e);
        end
    end
end

function s = ff_suffix(ff)
if ischar(ff), s = '+FFp'; elseif ff, s = '+FF'; else, s = ''; end
end
