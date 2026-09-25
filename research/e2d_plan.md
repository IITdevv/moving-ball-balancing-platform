# E2d: capture-envelope vs friction-budget mapping (pre-registered, not yet run)

**Purpose:** quantify the physical cost of capture authority: how much capture envelope a given
allowed friction demand buys. **This is a mapping experiment with no pass/fail rule.**
- It is not another attempt to satisfy the E2 rule.
- The E2, E2c and E2b results and classifications are unchanged.

**Fixed:**
- the E2/E2c scenario, sweep (0.10–1.30 m/s), both servo models, noise, carriage limits, failure
  checks and capture definition;
- the two-frame estimator start;
- the joint LQR+SR with the original weights;
- the predictive friction filter of E2b (tilt change reduced first, then carriage), with N/m ≥ 2.

**Varied:** only the filter's explicit limit, μ_limit ∈ {0.08, 0.10, 0.12, 0.15 (E2b reference)}.
No LQR weight is changed between cases.

**Reported per budget and servo model:**
- continuous capture envelope;
- settling time (to 5 mm) at matched speeds and at the envelope;
- peak carriage displacement;
- peak tray angle;
- minimum N/m;
- peak actual μ_req;
- percentage of control steps with the limiter active;
- rolling/contact failures (slip, contact loss).

The tilt-only E2c envelope (0.60 / 0.55 m/s) is shown as a reference line.

**Expected, stated in advance:**
- The quasi-static demand is 0.4 |ẍ_rel|/(N/m), so a budget μ allows a relative deceleration of about
  2.5 μ g (N/m ≈ g).
- μ = 0.08 allows about 1.96 m/s², close to the 15° tilt authority (1.81 m/s²). The envelope should
  therefore approach the tilt-only value as the budget approaches the tilt-only maximum (≈ 0.077).
- The predictor neglects the first-order servo's rate-jump impulses and uses spin 0, so the realised
  μ may exceed μ_limit slightly. That will be reported as found.

E1 (coordinated transport) follows E2d, with its own pre-registered plan.
