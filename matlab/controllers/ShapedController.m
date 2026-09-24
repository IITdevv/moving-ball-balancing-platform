classdef ShapedController < handle
    %SHAPEDCONTROLLER '+SR' option: slew/acceleration-limited command shaping (mirror of python Shaped).
    %   The shaped command moves toward the inner output with |du/dt| <= rate_max, |d2u/dt2| <= accel_max,
    %   braking with the exact discrete stopping distance (brake_speed), applied to the error AND to the
    %   distance to the mechanical tilt stop; the inner estimator is told the SHAPED (applied) command.
    properties
        name; design_model; ff_preview = 0
        inner; rate_max; accel_max; Ts; lim
        u = zeros(2, 1)
        v = zeros(2, 1)
    end
    properties (Dependent)
        xhat
    end
    methods
        function obj = ShapedController(inner, p)
            obj.inner = inner;
            obj.rate_max = p.command_shaping.rate_max; obj.accel_max = p.command_shaping.accel_max;
            obj.Ts = p.sensor.sample_time; obj.lim = p.plate.tilt_limit;
            obj.name = [inner.name '+SR'];
            obj.design_model = [inner.design_model '; command shaping (rate/accel limited)'];
            if isprop(inner, 'ff_preview'), obj.ff_preview = inner.ff_preview; end
        end
        function x = get.xhat(obj)
            x = obj.inner.xhat;
        end
        function reset(obj)
            obj.inner.reset(); obj.u = zeros(2, 1); obj.v = zeros(2, 1);
        end
        function u = step(obj, t, y, ref, ac)
            u_des = min(max(obj.inner.step(t, y, ref, ac), -obj.lim), obj.lim);
            e = u_des - obj.u;
            dv = obj.accel_max*obj.Ts;
            vb = @(dist) arrayfun(@(dd) ShapedController.brake_speed(dd, dv, obj.Ts), dist);
            v_target = sign(e) .* min(vb(abs(e)), obj.rate_max);
            % the mechanical tilt stop is a braking constraint too: never need an unbraked stop at +-lim
            v_target = min(max(v_target, -vb(obj.u + obj.lim)), vb(obj.lim - obj.u));
            obj.v = obj.v + min(max(v_target - obj.v, -dv), dv);
            obj.u = min(max(obj.u + obj.v*obj.Ts, -obj.lim), obj.lim);
            if isprop(obj.inner, 'u_prev'), obj.inner.u_prev = obj.u; end
            u = obj.u;
        end
    end
    methods (Static)
        function v = brake_speed(d, dv, Ts)
            % Largest speed that can be stopped within distance d >= 0 with per-step speed decrements dv:
            % a speed in [m dv, (m+1) dv) travels Ts*((m+1) v - dv m (m+1)/2) before stopping.
            d = max(d, 0); m = 0;
            while true
                v = (d/Ts + dv*m*(m+1)/2)/(m+1);
                if v < (m+1)*dv, return; end
                m = m + 1;
            end
        end
    end
end
