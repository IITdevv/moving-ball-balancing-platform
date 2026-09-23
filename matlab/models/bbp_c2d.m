function [Ad, Bd, Ed] = bbp_c2d(A, B, E, Ts)
%BBP_C2D Exact ZOH discretisation of [B E] via the augmented matrix exponential.
n = size(A, 1); mb = size(B, 2); m = mb + size(E, 2);
M = zeros(n + m);
M(1:n, 1:n) = A;
M(1:n, n+1:end) = [B, E];
Md = expm(M * Ts);
Ad = Md(1:n, 1:n);
Bd = Md(1:n, n+1:n+mb);
Ed = Md(1:n, n+mb+1:end);
end
