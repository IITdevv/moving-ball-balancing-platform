classdef OpenLoopController < handle
    %OPENLOOPCONTROLLER Open-loop command cmd = fun(t, ac_meas).
    properties
        name = 'open_loop'
        design_model = 'none'
        fun
        xhat = nan(4, 1)
    end
    methods
        function obj = OpenLoopController(fun)
            obj.fun = fun;
        end
        function reset(~)
        end
        function u = step(obj, t, ~, ~, ac_meas)
            u = obj.fun(t, ac_meas);
            u = u(:);
        end
    end
end
