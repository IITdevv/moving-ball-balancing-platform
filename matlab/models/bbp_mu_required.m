function mu = bbp_mu_required(N, Ft)
%BBP_MU_REQUIRED Friction coefficient needed for rolling without slip; Inf when N <= 0.
if N > 0, mu = hypot(Ft(1), Ft(2))/N; else, mu = Inf; end
end
