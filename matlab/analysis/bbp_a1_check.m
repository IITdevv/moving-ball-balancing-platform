function r = bbp_a1_check(log, log_frame)
%BBP_A1_CHECK Assumption-A1 deviation: max |ball position difference| quasi-static (log) vs full model (log_frame) [mm].
A1_TOL_MM = 1.0;
n = min(height(log), height(log_frame));
d = hypot(log.x(1:n) - log_frame.x(1:n), log.y(1:n) - log_frame.y(1:n));
r.a1_dev_max_mm = 1e3*max(d);
r.a1_ok = r.a1_dev_max_mm <= A1_TOL_MM && height(log) == height(log_frame);
end
