function prof = bbp_stationary(duration)
%BBP_STATIONARY Carriage at rest at Xc = 0.
if nargin < 1, duration = 10; end
prof = bbp_carriage_profile([duration 0 0], 0, 'stationary');
end
