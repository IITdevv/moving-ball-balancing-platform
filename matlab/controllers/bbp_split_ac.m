function [ac_now, ac_ff] = bbp_split_ac(ac)
%BBP_SPLIT_AC ac = scalar (measured now) or [ac_now; ac_for_feedforward] (preview of the planned profile).
if numel(ac) == 1, ac_now = ac; ac_ff = ac; else, ac_now = ac(1); ac_ff = ac(2); end
end
