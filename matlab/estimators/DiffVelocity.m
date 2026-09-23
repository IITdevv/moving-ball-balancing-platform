classdef DiffVelocity < handle
    %DIFFVELOCITY Velocity from a first-order-filtered backward difference of measured position.
    properties
        name = 'diff'
        Ts
        a
        y_prev = []
        v = zeros(2, 1)
        missed = 0
    end
    methods
        function obj = DiffVelocity(p)
            obj.Ts = p.sensor.sample_time;
            tf = p.pid.deriv_filter_tau;
            obj.a = tf/(tf + obj.Ts);
        end
        function reset(obj)
            obj.y_prev = []; obj.v = zeros(2, 1); obj.missed = 0;
        end
        function x = update(obj, y, ~, ~)
            % Dropped frame (NaN): hold the last valid position and velocity; next difference spans the gap.
            if any(isnan(y))
                obj.missed = obj.missed + 1;
                if isempty(obj.y_prev), x = nan(4, 1); else, x = [obj.y_prev; obj.v]; end
                return
            end
            if isempty(obj.y_prev)
                obj.v = zeros(2, 1);
            else
                obj.v = obj.a*obj.v + (1 - obj.a)*(y - obj.y_prev)/(obj.Ts*(obj.missed + 1));
            end
            obj.missed = 0;
            obj.y_prev = y;
            x = [y; obj.v];
        end
    end
end
