function e = bbp_rot_validity(ad, bd, add, bdd, x, y, vx, vy, p)
%BBP_ROT_VALIDITY Order-of-magnitude bound on neglected rotating-frame accelerations (docs section 6).
om = sqrt(ad.^2 + bd.^2);
om_dot = sqrt(add.^2 + bdd.^2 + (ad .* bd).^2);
rho = sqrt(x.^2 + y.^2 + p.ball.radius^2);
e = om_dot .* rho + om.^2 .* rho + 2 * om .* sqrt(vx.^2 + vy.^2);
end
