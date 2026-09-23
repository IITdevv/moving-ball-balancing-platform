function R = bbp_rotation(alpha, beta)
%BBP_ROTATION Plate orientation R = R_Y(alpha)*R_x(-beta); columns are x_T, y_T, n (world).
ca = cos(alpha); sa = sin(alpha); cb = cos(beta); sb = sin(beta);
R = [ ca, -sa*sb, sa*cb;
      0,   cb,    sb;
     -sa, -ca*sb, ca*cb];
end
