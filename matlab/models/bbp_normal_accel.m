function n = bbp_normal_accel(alpha, beta, ac, p)
%BBP_NORMAL_ACCEL Normal force per unit mass N/m; contact lost if <= 0.
n = cos(beta) .* (p.gravity .* cos(alpha) + ac .* sin(alpha));
end
