function prof = bbp_carriage_profile(segments, x0, name)
%BBP_CARRIAGE_PROFILE Piecewise-constant-jerk carriage profile (mirror of python CarriageProfile).
%   segments: n-by-3 [duration, jerk, accel_override]; accel_override = NaN keeps the current accel.
if nargin < 2, x0 = 0; end
if nargin < 3, name = 'custom'; end
n = size(segments, 1);
prof.name = name;
prof.seg = segments;
prof.t0 = [0; cumsum(segments(:, 1))];
prof.start = zeros(n, 4);
X = x0; V = 0; A = 0;
for i = 1:n
    T = segments(i, 1); j = segments(i, 2);
    if ~isnan(segments(i, 3)), A = segments(i, 3); end
    prof.start(i, :) = [X, V, A, j];
    Xn = X + V*T + A*T^2/2 + j*T^3/6;
    Vn = V + A*T + j*T^2/2;
    An = A + j*T;
    X = Xn; V = Vn; A = An;
end
prof.end_state = [X, V, A];
prof.duration = prof.t0(end);
end
