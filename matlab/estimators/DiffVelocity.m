classdef DiffVelocity < handle
    %DIFFVELOCITY Velocity from a first-order-filtered backward difference of measured position.
    properties
        name = 'diff'
        Ts
        a
        y_prev = []
        v = zeros(2, 1)
    end
    methods
        function obj = DiffVelocity(p)
            obj.Ts = p.sensor.sample_time;
            tf = p.pid.deriv_filter_tau;
            obj.a = tf/(tf + obj.Ts);
        end
        function reset(obj)
            obj.y_prev = []; obj.v = zeros(2, 1);
        end
        function x = update(obj, y, ~, ~)
            if isempty(obj.y_prev)
                obj.v = zeros(2, 1);
            else
                obj.v = obj.a*obj.v + (1 - obj.a)*(y - obj.y_prev)/obj.Ts;
            end
            obj.y_prev = y;
            x = [y; obj.v];
        end
    end
end
