function m = bbp_integrate_mask(u_unsat, lim, e)
%BBP_INTEGRATE_MASK Conditional integration: freeze an axis saturated in the direction the error deepens.
m = ~(((u_unsat > lim) & (e < 0)) | ((u_unsat < -lim) & (e > 0)));
end
