function g = bbp_ref_with_derivs(fun, smooth, h)
%BBP_REF_WITH_DERIVS t -> [r, r_dot, r_ddot] (N x 6) by central differences; zero derivatives if not smooth.
if nargin < 3, h = 1e-4; end
g = @(t) eval_ref(fun, smooth, h, t(:));
end

function out = eval_ref(fun, smooth, h, t)
r = fun(t);
if ~smooth
    out = [r, zeros(size(r)), zeros(size(r))];
else
    rp = fun(t + h); rm = fun(t - h);
    out = [r, (rp - rm)/(2*h), (rp - 2*r + rm)/(h*h)];
end
end
