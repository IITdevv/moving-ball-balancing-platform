function r = bbp_ref_step(t, xr, yr, t_step)
%BBP_REF_STEP Step reference to (xr, yr) at t_step.
if nargin < 2, xr = 0.03; end
if nargin < 3, yr = -0.02; end
if nargin < 4, t_step = 1.0; end
on = double(t(:) >= t_step);
r = [xr*on, yr*on];
end
