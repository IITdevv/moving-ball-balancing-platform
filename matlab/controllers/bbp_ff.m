function u = bbp_ff(p, ff, ac)
%BBP_FF Quasi-static carriage-acceleration feedforward alpha_ff = atan(ac/g) (zero if disabled).
if ff, u = [atan(ac/p.gravity); 0]; else, u = zeros(2, 1); end
end
