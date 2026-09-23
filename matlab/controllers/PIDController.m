classdef PIDController < handle
    %PIDCONTROLLER u = -(Kp e + Ki int(e) + Kd (v_f - r_dot)) + r_ddot/k + u_ff, e = y - r.
    properties
        name
        design_model = 'ideal 4-state (per-axis k/s^2), analytic pole placement'
        p; ff; g; lim; Ts; vel
        I = zeros(2, 1)
        xhat = nan(4, 1)
    end
    methods
        function obj = PIDController(p, ff)
            if nargin < 2, ff = false; end
            obj.p = p; obj.ff = ff; obj.g = bbp_pid_gains(p);
            obj.lim = p.plate.tilt_limit; obj.Ts = p.sensor.sample_time;
            obj.vel = DiffVelocity(p);
            if ff, obj.name = 'PID+FF'; else, obj.name = 'PID'; end
        end
        function reset(obj)
            obj.vel.reset(); obj.I = zeros(2, 1); obj.xhat = nan(4, 1);
        end
        function u = step(obj, ~, y, ref, ac)
            [r, rd, u_ref] = bbp_split_ref(ref, obj.p);
            obj.xhat = obj.vel.update(y(:), [], []);
            e = obj.xhat(1:2) - r;          % == y - r for a valid frame
            u_unsat = -(obj.g.Kp*e + obj.g.Ki*obj.I + obj.g.Kd*(obj.xhat(3:4) - rd)) + u_ref + bbp_ff(obj.p, obj.ff, ac);
            u = min(max(u_unsat, -obj.lim), obj.lim);
            obj.I = obj.I + obj.Ts*e.*bbp_integrate_mask(u_unsat, obj.lim, e);
        end
    end
end
