function prof = bbp_out_and_back(kind, p, distance, t_wait, dwell, t_end_wait, scale)
%BBP_OUT_AND_BACK Wait, move +distance, dwell, move back, wait (trapezoid or scurve).
if nargin < 3, distance = 0.40; end
if nargin < 4, t_wait = 0.5; end
if nargin < 5, dwell = 1.5; end
if nargin < 6, t_end_wait = 2.0; end
if nargin < 7, scale = 1.0; end
v = p.carriage.v_max*scale; a = p.carriage.a_max*scale; j = p.carriage.j_max*scale;
if strcmp(kind, 'trapezoid')
    mv = @(s) trap_move(distance, v, a, s);
else
    mv = @(s) scurve_move(distance, v, a, j, s);
end
segs = [t_wait 0 0; mv(1); dwell 0 0; mv(-1); t_end_wait 0 0];
prof = bbp_carriage_profile(segs, -distance/2, sprintf('%s_x%g', kind, scale));
end

function s = trap_move(d, v, a, sg)
ta = v/a; tc = d/v - v/a;
if tc < 0, error('move too short to reach v_max'); end
s = [ta 0 sg*a; tc 0 0; ta 0 -sg*a];
end

function s = scurve_move(d, v, a, j, sg)
tj = a/j; ta = v/a - tj;
d_acc = v*(v/a + a/j)/2;
tc = (d - 2*d_acc)/v;
if ta < 0 || tc < 0, error('limits not reached'); end
s = [tj sg*j 0; ta 0 NaN; tj -sg*j NaN; tc 0 NaN; tj -sg*j NaN; ta 0 NaN; tj sg*j NaN];
end
