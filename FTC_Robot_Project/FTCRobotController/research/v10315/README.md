# Flywheel estimation and regulation • V10.3.15 offline branch

[Protocol](PROTOCOL.md) · [Study runner](run.py) · [Replay](identification.py) · [Counterfactuals](comparison.py) · [V10.3.12 derivation](../v10312/README.md)

**Keep the first-order research baseline and the physical V10.3.9 PI controller.** The damped split observer remains the leading balanced candidate. A constant correction gain nearly matched its synthetic tracking with half the desktop cost. Neither accurately isolated external loads.

![Historical replay and synthetic policy comparison](results/overview.png)

## Rebuild and interpretation

Use the [pinned numerical environment](../offline/requirements.txt) with Python 3.14.11. From this directory, run `python -B run.py` or supply the path to FTC-CoreHex-31552803.zip as the only argument. The original reader verifies the frozen digest, CRCs and 414 manifest hashes. The runner checks agreement with recorded PI, model propagation over split intervals, numerical tail handling, deterministic paired trials and command bounds. Tables and the figure regenerate in results. Individual traces stay outside Git. Existing deployed settings, raw data and prior research are unchanged. This branch contains no Android, device, live control or deployment interface.

## Identification and uncertainty

Use the original seven V10.3.7/8 spin-ups before the transfer row and the two previously examined V10.3.9 replays. The [baseline study](../offline/README.md) covers prior-duty alignment, bootstrap sensitivity, model drift across older experiments, exact propagation, voltage offset and quadratic drag. Local parameters describe effective response, not physical constants. The new robust loss replaces e² by 2s²(√(1+(e/s)²)−1) at s = 300/14 RPM. The rounded likelihood integrates a 20 RPM Gaussian over each encoder bin, minimizing −log[Φ((q/2−|e|)/20)−Φ((−q/2−|e|)/20)], q = 300/7 RPM. Differencing in log space avoids tail cancellation. The assumed scale and independence are working approximations.

| Candidate | Whole-session CV RPM | V10.3.9 RPM |
|---|---:|---:|
| First order |26.767|48.569|
| Quadratic drag |26.545|47.255|
| Robust first order |26.854|47.121|
| Bin likelihood |26.765|48.764|

[Robust parameters](results/fits.csv) K = 555.43 RPM/V, V₀ = 1.990 V, τ = 2.590 s improve both old replays slightly but worsen pooled validation. Even for the preferred baseline, signed prediction minus measurement bias grew from 9.1 and 6.7 RPM before three seconds to 49.7 and 63.2 RPM afterward. [Residuals](results/residuals.csv) show lag-one correlations of 0.65 and 0.77. This undermines row-wise independence. Additional physical regimes are required before reconsidering the model.

For one-step prediction, replay the split filter with measured intervals. For a Luenberger alternative use the 65 ms steady Riccati gain after 1,500 iterations, propagate with measured intervals and evaluate covariance with the fixed-gain Joseph update. Estimate an empirical multiplier from the pooled 95th percentile of absolute standardized one-step errors when each training session is omitted in turn. Split gain uses 2.317 instead of 1.96 and achieves 94.5% and 96.4% [coverage](results/innovations.csv) versus 91.7% and 90.1%. The fixed correction gain uses 2.234 and achieves 94.5% and 95.5%. Interval half-widths average 39.9 and 38.5 RPM respectively. These are old replay checks, without distribution-free coverage guarantees. An EKF adds no linearization benefit to this affine-in-state prediction with known input. Nonlinear plant sensitivity is tested separately.

## Independent synthetic comparison

Across 48 distinct seeds, both the original linear and nonlinear drag plants receive matched gain (±5.5%), time constant (±11%), effective dead voltage (±0.075 V), battery (12–13.4 V), encoder noise (2–10 RPM before rounding), two historical timing logs and optional synthetic delay bursts. The alternative plant is structurally distinct but shares calibration data. Six profiles cover unloaded operation, a sustained step, instantaneous speed loss, two pulses, exponential decay and a varying-frequency loss. The age proxy is clipped at 95% of interval. The simulation intentionally stresses delayed data. It does not execute hardware freshness logic or validate electrical, thermal, mechanical or timing safety.

All 864 synthetic trials completed without a modeled RPM guard stop. RMSE is the sample-weighted error from 7 s within each trial, averaged equally across trials. Variation sums successive absolute voltage changes. Recovery requires 250 ms continuously sampled within ±25 RPM of 2250, beginning at release. Report time to confirmation capped at 3 s. Censored cases remain at 3 s. Idle uses a nominal onset. Peak is positive overshoot after release. Time is median desktop decision cost excluding plant and I/O. Simulated command ceilings remain active after smoothing.

| Method | RPM | Variation V | Recovery s | Peak RPM | Worst RMSE | µs |
|---|---:|---:|---:|---:|---:|---:|
| PI |18.57|13.05|0.705|9.59|48.78|2.2|
| Damping only |19.98|8.95|0.704|10.45|51.93|2.5|
| Damped split |15.37|11.68|0.510|10.20|44.13|12.9|
| Faster release |15.29|13.63|0.519|7.67|44.94|13.2|
| Confidence weighting |17.69|9.75|0.615|9.82|46.09|13.9|
| Fixed gain |15.41|11.79|0.508|10.17|44.69|6.5|
| RLS |15.57|15.20|0.537|9.32|41.89|11.3|
| MPC12 |16.31|14.29|0.522|10.26|46.48|48.6|
| Two-move MPC |12.92|23.08|0.446|11.29|37.18|87.1|

[Paired uncertainty](results/paired.csv) resamples 4,000 sets of whole seeds, keeping both plants together. The damped split beats PI on 74/96 trajectories with mean differences −3.20 RPM (95% interval −4.77 to −1.91) and −1.37 V (−1.89 to −0.85). Its worst paired tracking deterioration was 2.63 RPM. Mean square voltage went from 37.481 to 37.476 V². This is only an effort proxy. Four PI and four damping-only recoveries were censored versus zero for split. [Load groups](results/by_load.csv) show split helped idle regulation (13.13 to 5.87 RPM) far more than impulse response (21.62 to 21.39 RPM). Confidence intervals describe these assumptions only, with shared historical logs and no multiple-comparison adjustment.

The confidence variant scales the bounded trim by min(1, |b+d| / (2√Var(b+d))) while keeping 200 ms damping. It reduced variation by 1.93 V versus split but increased error 2.32 RPM. Its mean confidence weight was 0.309. The weight column is meaningful only for this variant. The heuristic is not a probability of benefit. Faster downward command release (70 ms) reduced overshoot but increased variation versus split by 1.95 V without a clear RMSE gain. Fixed gain differed from split by only 0.04 RPM (−0.09 to +0.16), with slightly higher variation. Fast-state error against injected equilibrium loss was 95.8 RPM for split versus 75.7 for a zero estimate. Impulses change speed directly. These offset states remain inadequate for physical event classification.

RLS applies only the eight-second offset correction. The [prior excitation study](../v10311/README.md) showed the gain estimate was noise-sensitive and ill-conditioned under regulation. MPC12 selects one ramp target. Two-move MPC searches up to 81 target pairs for 4 and 8 samples over a 12-step horizon, including a terminal squared-error weight 0.30 and squared command changes weighted 125. Both predict under the same single-bias model, replan each sample, enforce voltage and rate bounds and screen predicted speed. Several design changes were bundled, so no single cause is established. Two-move MPC cut error but nearly doubled variation versus split. Deprioritize it under a smoothness requirement.

[Eight-objective Pareto flags](results/policies.csv) include tracking, variation, mean square voltage, overshoot, capped recovery, fast-state error, worst tracking and median cost. All nine survived. This high-dimensional frontier alone does not select an implementation. Next test fixed versus varying gain with independently timed measurements and withheld hardware configurations. No coefficient change or physical deployment is recommended.
