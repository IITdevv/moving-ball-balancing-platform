function c = bbp_make_controller(cid, p)
%BBP_MAKE_CONTROLLER Factory from ids like 'PID', 'PID+FF', 'LQR-diff', 'LQR-kf+FF', 'LQI-kf'.
if endsWith(cid, '+FFp'), ff = 'preview'; else, ff = endsWith(cid, '+FF'); end
parts0 = strsplit(cid, '+'); base = parts0{1};
if strcmp(base, 'PID')
    c = PIDController(p, ff);
else
    parts = strsplit(base, '-');
    c = LQRController(p, parts{2}, strcmp(parts{1}, 'LQI'), ff, strcmp(parts{1}, 'LQRs'));
end
end
