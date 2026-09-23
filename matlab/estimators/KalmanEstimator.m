classdef KalmanEstimator < handle
    %KALMANESTIMATOR Steady-state Kalman filter: predict with applied command and measured ac, then correct.
    properties
        name = 'kf'
        Ad; Bd; Ed; C; Mk; n
        x = []
    end
    methods
        function obj = KalmanEstimator(p, servo)
            if nargin < 2, servo = false; end
            if servo, d = bbp_kalman_servo_design(p); else, d = bbp_kalman_design(p); end
            obj.n = size(d.Ad, 1);
            obj.Ad = d.Ad; obj.Bd = d.Bd; obj.Ed = d.Ed; obj.C = d.C; obj.Mk = d.Mk;
        end
        function reset(obj)
            obj.x = [];
        end
        function xo = update(obj, y, u_prev, ac_prev)
            % Dropped frame (NaN): prediction only, no correction.
            if isempty(obj.x)
                if any(isnan(y)), xo = nan(obj.n, 1); return; end
                obj.x = [y; zeros(obj.n - 2, 1)];
            else
                xm = obj.Ad*obj.x + obj.Bd*u_prev + obj.Ed*ac_prev;
                if any(isnan(y)), obj.x = xm; else, obj.x = xm + obj.Mk*(y - obj.C*xm); end
            end
            xo = obj.x;
        end
    end
end
