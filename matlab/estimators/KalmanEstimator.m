classdef KalmanEstimator < handle
    %KALMANESTIMATOR Steady-state Kalman filter: predict with applied command and measured ac, then correct.
    properties
        name = 'kf'
        Ad; Bd; Ed; C; Mk
        x = []
    end
    methods
        function obj = KalmanEstimator(p)
            d = bbp_kalman_design(p);
            obj.Ad = d.Ad; obj.Bd = d.Bd; obj.Ed = d.Ed; obj.C = d.C; obj.Mk = d.Mk;
        end
        function reset(obj)
            obj.x = [];
        end
        function xo = update(obj, y, u_prev, ac_prev)
            if isempty(obj.x)
                obj.x = [y; 0; 0];
            else
                xm = obj.Ad*obj.x + obj.Bd*u_prev + obj.Ed*ac_prev;
                obj.x = xm + obj.Mk*(y - obj.C*xm);
            end
            xo = obj.x;
        end
    end
end
