function [ax, ay] = bbp_accel(alpha, beta, ac, p)
%BBP_ACCEL Ball acceleration relative to the tray (quasi-static model, docs section 3).
g = p.gravity; gam = p.gamma;
ax = gam .* (g .* sin(alpha) - ac .* cos(alpha));
ay = gam .* (g .* cos(alpha) .* sin(beta) + ac .* sin(alpha) .* sin(beta));
end
