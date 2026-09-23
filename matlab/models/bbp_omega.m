function [W, Wd] = bbp_omega(be, ad, bd, add, bdd)
%BBP_OMEGA Plate angular velocity/acceleration in tray-frame components (docs section 6).
cb = cos(be); sb = sin(be);
W = [-bd; ad*cb; ad*sb];
Wd = [-bdd; add*cb - ad*bd*sb; add*sb + ad*bd*cb];
end
