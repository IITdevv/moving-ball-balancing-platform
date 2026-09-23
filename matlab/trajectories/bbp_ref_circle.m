function r = bbp_ref_circle(t, radius, period, t_start, t_ramp)
%BBP_REF_CIRCLE Circle about the centre with smoothstep radius ramp (continuous reference).
if nargin < 2, radius = 0.04; end
if nargin < 3, period = 4.0; end
if nargin < 4, t_start = 1.0; end
if nargin < 5, t_ramp = 1.0; end
w = 2*pi/period;
s = max(t(:) - t_start, 0);
q = min(max(s/t_ramp, 0), 1);
q = radius*q.*q.*(3 - 2*q);
r = [q.*cos(w*s), q.*sin(w*s)];
end
