function r = bbp_analyze_linear_model(p)
%BBP_ANALYZE_LINEAR_MODEL Eigenvalues, controllability/observability ranks, Jordan structure.
[A, B, C, D, E] = bbp_linear_model(p);
r.A = A; r.B = B; r.C = C; r.D = D; r.E = E;
r.eig = eig(A);
r.rank_ctrb = rank(ctrb(A, B));
r.rank_obsv = rank(obsv(A, C));
r.geometric_mult_zero = 4 - rank(A);
r.disturbance_matched = rank([B, E]) == rank(B);
end
