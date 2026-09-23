classdef LQRController < handle
    %LQRCONTROLLER u = -K (xhat - [r; r_dot]) [- Ki xi] + r_ddot/k + u_ff with a selectable estimator.
    properties
        name; design_model
        p; ff; ff_preview = 0; integral; servo = false; d; K; lim; Ts; est
        xi = zeros(2, 1)
        u_prev = zeros(2, 1)
        ac_prev = 0
        xhat = nan(4, 1)
    end
    methods
        function obj = LQRController(p, estimator, integral, ff, servo)
            if nargin < 2, estimator = 'diff'; end
            if nargin < 3, integral = false; end
            if nargin < 4, ff = false; end
            if nargin < 5, servo = false; end
            obj.p = p; obj.ff = ~isequal(ff, false); obj.ff_preview = bbp_ff_preview_time(p, ff); obj.integral = integral;
            obj.servo = servo;
            if servo, obj.d = bbp_lqr_servo_design(p); else, obj.d = bbp_lqr_design(p, integral); end
            obj.K = obj.d.K;
            obj.lim = p.plate.tilt_limit; obj.Ts = p.sensor.sample_time;
            if strcmp(estimator, 'diff'), obj.est = DiffVelocity(p); else, obj.est = KalmanEstimator(p, servo); end
            if servo, b = 'LQRs'; elseif integral, b = 'LQI'; else, b = 'LQR'; end
            obj.name = sprintf('%s[%s]', b, obj.est.name);
            if ischar(ff), obj.name = [obj.name '+FFp']; elseif ff, obj.name = [obj.name '+FF']; end
            if servo, obj.design_model = 'servo-augmented 6-state (G7 mitigation), ZOH-discretised, Bryson-weighted DARE';
            else, obj.design_model = 'ideal 4-state, ZOH-discretised, Bryson-weighted DARE'; end
            if integral, obj.design_model = [obj.design_model ' + position integrators']; end
        end
        function reset(obj)
            obj.est.reset(); obj.xi = zeros(2, 1); obj.u_prev = zeros(2, 1); obj.ac_prev = 0; obj.xhat = nan(4, 1);
        end
        function u = step(obj, ~, y, ref, ac)
            y = y(:);
            [r, rd, u_ref] = bbp_split_ref(ref, obj.p);
            [ac, ac_ff] = bbp_split_ac(ac);
            xh = obj.est.update(y, obj.u_prev, obj.ac_prev);
            obj.xhat = xh(1:4);
            if obj.servo
                u0 = u_ref + bbp_ff(obj.p, obj.ff, ac_ff);
                u_unsat = u0 - obj.K*(xh - [r; rd; u0]);
                u = min(max(u_unsat, -obj.lim), obj.lim);
                obj.u_prev = u; obj.ac_prev = ac;
                return
            end
            err = obj.xhat - [r; rd];
            if obj.integral
                u_unsat = -(obj.K(:, 1:4)*err + obj.K(:, 5:6)*obj.xi);
            else
                u_unsat = -(obj.K*err);
            end
            u_unsat = u_unsat + u_ref + bbp_ff(obj.p, obj.ff, ac_ff);
            u = min(max(u_unsat, -obj.lim), obj.lim);
            if obj.integral
                if any(isnan(y)), e = obj.xhat(1:2) - r; else, e = y - r; end
                obj.xi = obj.xi + obj.Ts*e.*bbp_integrate_mask(u_unsat, obj.lim, e);
            end
            obj.u_prev = u; obj.ac_prev = ac;
        end
    end
end
