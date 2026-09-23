function [r, rd, u_ref] = bbp_split_ref(ref, p)
%BBP_SPLIT_REF ref = [r(2)] or [r; r_dot; r_ddot] (6) -> (r, r_dot, r_ddot/k).
ref = ref(:);
if numel(ref) == 2
    r = ref; rd = zeros(2, 1); u_ref = zeros(2, 1);
else
    r = ref(1:2); rd = ref(3:4); u_ref = ref(5:6)/p.k;
end
end
