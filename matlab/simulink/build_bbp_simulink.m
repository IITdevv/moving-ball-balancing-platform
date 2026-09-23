function mdl = build_bbp_simulink()
%BUILD_BBP_SIMULINK Programmatically build a block-level Simulink model of the verified script design:
%   discrete LQR + steady-state Kalman controller (exact state-space form, Ts = 20 ms) -> tilt saturation
%   -> continuous servo plant (MATLAB Function block calling bbp_f_servo) -> 6 integrators.
%   Solver ode4 (classical RK4) with 1 ms step = the script engine's integrator.
root = setup_paths(); p = load_params();
mdl = 'bbp_lqr_kf';
if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl); load_system(mdl);
Ts = p.sensor.sample_time; lim = p.plate.tilt_limit;
K = bbp_controller_ss('LQR-kf', p);
set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'ode4', 'FixedStep', num2str(p.simulation.dt_integrator), ...
    'StopTime', '6', 'SaveOutput', 'on', 'SaveFormat', 'Dataset', 'ReturnWorkspaceOutputs', 'on');
z0 = [0.04; 0.03; 0; 0; 0; 0];
add_block('simulink/Discrete/Discrete State-Space', [mdl '/Controller'], 'A', mat2str(K.A, 17), 'B', mat2str(K.B, 17), ...
    'C', mat2str(K.C, 17), 'D', mat2str(K.D, 17), 'X0', mat2str([z0(1:2); 0; 0], 17), 'SampleTime', num2str(Ts), ...
    'Position', [120 60 250 110]);
add_block('simulink/Discontinuities/Saturation', [mdl '/TiltLimit'], 'UpperLimit', num2str(lim, 17), ...
    'LowerLimit', num2str(-lim, 17), 'Position', [300 65 340 105]);
add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/ServoBallPlant'], 'Position', [400 50 520 120]);
cfg = get_param(mdl, 'Object'); ch = cfg.find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/ServoBallPlant']);
ch.Script = sprintf(['function dz = f(z, u)\n' ...
    'coder.extrinsic(''bbp_plant_deriv'');\n' ...
    'dz = zeros(6, 1);\n' ...
    'dz = bbp_plant_deriv(z, u);\n']);
add_block('simulink/Continuous/Integrator', [mdl '/State'], 'InitialCondition', mat2str(z0, 17), 'Position', [580 65 620 105]);
add_block('simulink/Signal Routing/Selector', [mdl '/Position'], 'InputPortWidth', '6', 'Indices', '[1 2]', ...
    'Position', [300 190 340 220], 'Orientation', 'left');
add_block('simulink/Sinks/Out1', [mdl '/z'], 'Position', [690 75 720 95]);
add_block('simulink/Sinks/Out1', [mdl '/u'], 'Position', [400 140 430 160]);
add_line(mdl, 'Controller/1', 'TiltLimit/1', 'autorouting', 'smart');
add_line(mdl, 'TiltLimit/1', 'ServoBallPlant/2', 'autorouting', 'smart');
add_line(mdl, 'TiltLimit/1', 'u/1', 'autorouting', 'smart');
add_line(mdl, 'ServoBallPlant/1', 'State/1', 'autorouting', 'smart');
add_line(mdl, 'State/1', 'ServoBallPlant/1', 'autorouting', 'smart');
add_line(mdl, 'State/1', 'z/1', 'autorouting', 'smart');
add_line(mdl, 'State/1', 'Position/1', 'autorouting', 'smart');
add_line(mdl, 'Position/1', 'Controller/1', 'autorouting', 'smart');
save_system(mdl, fullfile(root, 'matlab', 'simulink', [mdl '.slx']));
end
