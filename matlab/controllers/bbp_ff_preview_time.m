function tp = bbp_ff_preview_time(p, mode)
%BBP_FF_PREVIEW_TIME Preview for planned carriage motion: servo lag + half a ZOH sample (0 = none).
if ischar(mode) && strcmp(mode, 'preview'), tp = p.actuator.tau + p.sensor.sample_time/2; else, tp = 0; end
end
