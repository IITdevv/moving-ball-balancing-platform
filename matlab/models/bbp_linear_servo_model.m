function [A6, B6, C6, D6, E6] = bbp_linear_servo_model(p)
%BBP_LINEAR_SERVO_MODEL 6-state model with first-order actuators (no rate limit).
[A, B, C, ~, E] = bbp_linear_model(p);
tau = p.actuator.tau;
A6 = [A, B; zeros(2, 4), -eye(2)/tau];
B6 = [zeros(4, 2); eye(2)/tau];
C6 = [C, zeros(2, 2)];
D6 = zeros(2, 2);
E6 = [E; zeros(2, 1)];
end
