function dz = bbp_plant_deriv(z, u)
%BBP_PLANT_DERIV Plant derivative for the Simulink model (servo variant, stationary carriage).
persistent p
if isempty(p), p = load_params(); end
dz = bbp_f_servo(z(:), u(:), 0, p);
end
