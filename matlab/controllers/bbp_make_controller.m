function c = bbp_make_controller(cid, p)
%BBP_MAKE_CONTROLLER Factory from '+'-separated ids (mirror of python make_controller):
%   base 'PID' | 'LQR-diff' | 'LQR-kf' | 'LQI-diff' | 'LQI-kf' | 'LQRs-kf' with options
%   FF (feedforward), FFp (preview feedforward), SR (command shaping), e.g. 'LQR-kf+FFp+SR'.
tok = strsplit(cid, '+'); base = tok{1}; opts = tok(2:end);
bad = setdiff(opts, {'FF', 'FFp', 'SR'});
if ~isempty(bad), error('unknown controller option(s) %s in %s', strjoin(bad, ','), cid); end
if any(strcmp(opts, 'FFp')), ff = 'preview'; else, ff = any(strcmp(opts, 'FF')); end
if strcmp(base, 'PID')
    c = PIDController(p, ff);
else
    parts = strsplit(base, '-');
    c = LQRController(p, parts{2}, strcmp(parts{1}, 'LQI'), ff, strcmp(parts{1}, 'LQRs'));
end
if any(strcmp(opts, 'SR')), c = ShapedController(c, p); end
end
