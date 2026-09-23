function a = bbp_authority(p)
%BBP_AUTHORITY Maximum tilt-induced ball acceleration gamma*g*sin(tilt_limit).
a = p.gamma * p.gravity * sin(p.plate.tilt_limit);
end
