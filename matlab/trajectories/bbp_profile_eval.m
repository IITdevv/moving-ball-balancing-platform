function [X, V, A] = bbp_profile_eval(prof, t)
%BBP_PROFILE_EVAL Carriage position, velocity, acceleration at times t (column vectors).
t = t(:);
nseg = size(prof.seg, 1);
idx = zeros(size(t));
for i = 1:nseg
    idx = idx + (t >= prof.t0(i));
end
idx = min(max(idx, 1), nseg);
S = prof.start(idx, :);
tau = max(t - prof.t0(idx), 0);
done = t >= prof.duration;
if any(done) && abs(prof.end_state(2)) > 1e-12
    error('profile evaluated past its end but does not end at rest');
end
segT = prof.seg(idx, 1);
tau(done) = segT(done);
X = S(:,1) + S(:,2).*tau + S(:,3).*tau.^2/2 + S(:,4).*tau.^3/6;
V = S(:,2) + S(:,3).*tau + S(:,4).*tau.^2/2;
A = S(:,3) + S(:,4).*tau;
V(done) = 0; A(done) = 0;
end
