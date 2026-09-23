function [A, B, C, D, E] = bbp_linear_model(p)
%BBP_LINEAR_MODEL Continuous ideal model q' = A q + B u + E ac, y = C q + D u.
k = p.k;
A = [0 0 1 0; 0 0 0 1; 0 0 0 0; 0 0 0 0];
B = [0 0; 0 0; k 0; 0 k];
E = [0; 0; -p.gamma; 0];
C = [1 0 0 0; 0 1 0 0];
D = zeros(2, 2);
end
