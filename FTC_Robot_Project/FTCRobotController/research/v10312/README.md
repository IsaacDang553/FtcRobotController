# V10.3.12 • Robust estimation and autonomous planning

[Interactive dashboard](Dashboard.html) · [Comparison protocol](PROTOCOL.md) · [Shadow proposal](SHADOW.md) · [Prior study](../v10311/README.md)

**Keep physical V10.3.9 unchanged.** The damped observer remains the most useful simulation candidate when error and voltage movement both matter. The load estimate itself is unreliable. For an arc, pick a reference according to the objective. For complete routines, uncertainty in travel time changed the first destination chosen by dynamic programming.

![Paired simulation and planning comparisons](results/overview.png)

## Reproduce

Run from research/v10312 with the Python 3.14.11 environment from d194504, or in Windows Command Prompt use

    py -3.14 -m venv .venv
    .venv\Scripts\python -m pip install -r ..\offline\requirements.txt
    .venv\Scripts\python -B run.py "%USERPROFILE%\Documents\FTC-CoreHex-31552803.zip"

[run.py](run.py) imports the existing numerical libraries, redirects derived output here and verifies the frozen archive through the original SHA-256, CRC and manifest checks. All source inputs remain external. Only compatible timing, spin-up and RobotLab files enter these comparisons. CSVs with per-trial traces are regenerated locally. The HTML requires the adjacent results directory for its plot and no server. Assertions check data sizes, observer transitions, covariance, invalid inputs, scenario counts, pulse design rank, actuator bounds in simulation and generated files. Timing numbers are desktop samples and vary by run.

Seeds and comparisons were specified in [PROTOCOL.md](PROTOCOL.md) before inspecting confirmation scores. The original V10.3.9 sessions and four coupled pulses have been examined previously. They are diagnostic replays and session-level checks, not new hardware confirmation. No policy was adjusted after the new confirmation runs. This study changes the scenario distribution from V10.3.11. Percent changes across releases cannot be interpreted as algorithm improvement.

## A • What is observable?

Let speed r, slow equilibrium offset b and fast offset d be in RPM. E = K max(0,u−V₀), with unchanged local research parameters from the [original fit](../offline/README.md). The continuous model with held effective voltage u is

    τ dr/dt = −r + E + b + d
    db/dt = 0                   dd/dt = −d/T              y = r + measurement error
    τ = 2.584878 s              T = 0.55 s

Add process noise to represent drift. Integrating the deterministic dynamics over measured interval h gives a = exp(−h/τ), l = exp(−h/T). The convolution of the two exponential kernels yields c = T(a−l)/(τ−T).

    x⁺ = F x + [(1−a)E, 0, 0]ᵀ
    F = [[a,1−a,c],[0,1,0],[0,0,l]]        H = [1,0,0]

The determinant of the stack H, HF, HF² is (1−a)c(l−1), nonzero for h > 0 here. Its magnitude shrinks as h³ at short intervals. Offsets separate mathematically because their assumed decay rates differ. A constant load and constant model mismatch still enter identically. A decay time chosen by the analyst does not establish a physical source.

With P⁻ = FPFᵀ + h diag(400,9,90000) and G = P⁻Hᵀ/(HP⁻Hᵀ+169), the deterministic error transition is (I−GH)F. The diagonal noise scaling approximates process uncertainty. [Stability diagnostics](results/stability.csv) sweep 32–140 ms. At 65 ms the observability condition number is 2,098 and final spectral radius is 0.9966. The product norm peaks at 1.16 and declines to 0.60 at 10 s. Initial uncertainty can amplify even with eventual contraction. These tests establish neither global stability nor convergence for arbitrary delays. The condition number of a three-row stack is sensitive to units and the shorter time span of faster sampling.

### Measurement likelihood and historical replay

[shadow.py](shadow.py) compares the normal update with conditioning on an encoder bin of width q = 300/7 RPM. Given latent noisy observation variance S = P⁻₀₀ + 4², standardize bin edges y ± q/2 about the predicted speed to get L and U. For standard normal density φ and CDF Φ, define

    Z = Φ(U)−Φ(L)
    m = (φ(L)−φ(U))/Z
    v = 1 + (Lφ(L)−Uφ(U))/Z − m²
    x⁺ = x⁻ + P⁻[:,0] m / √S
    P⁺ = P⁻ − (1−v) P⁻[:,0] P⁻[0,:] / S

This matches conditional first and second moments before returning to a Gaussian approximation. Very small Z uses the ordinary correction. No fallback occurred in the two archived spin-ups. [Replay](results/archive.csv) gives normal versus bin RMSE of 19.42 versus 19.92 and 19.07 versus 19.53 RPM. Approximate observed-speed coverage using the same ±1.96√(P⁻₀₀+169) bands was 90–92% versus 89%. These bands are a common diagnostic, not exact discrete predictive intervals. Undercoverage, correlated timing errors and uncertain encoder noise argue against trusting confidence outputs yet.

### Paired stress test

[robust.py](robust.py) crosses six load families with regular or clustered timing. Each of 120 independent seed draws supplies identical disturbances, parameter draws and sensor noise to five policies. Gain varies ±6%, time constant ±12%, effective offset ±0.08 V and supply from 12 to 13.45 V. Two archived timing traces supply intervals and cycle-end age. Age is capped at 95% of the interval as a delay proxy. The clustered case adds 45 ms interval and 35 ms age in two four-sample bursts. This deliberately explores degraded data outside nominal operation. It neither changes watchdogs nor simulates an entire safety state machine. Comparisons within a timing stratum are paired by method. Timing strata use different seeds, so their difference cannot isolate a causal delay effect.

Loads are absent, instantaneous 65–125 RPM speed loss, 0.35 s or 2.1 s equilibrium loss, 1.6 s triangle or two separated lobes. Equilibrium losses have 300–550 RPM amplitudes. Raw speed is sampled before the decision and rounded after 4 RPM Gaussian noise. Every synthetic run ends by 16 s. The reference is the earlier numerical PI port. Trim is bounded to ±0.1 V. Damping applies weight 1−exp(−h/0.20) to changes above 2100 RPM with the original ceiling reapplied. No modeled RPM stops occurred. No current, thermal, watchdog or mechanical qualification follows from that outcome.

| Method | Mean RPM RMSE | 95% paired difference | Variation V | Wins /120 | Desktop median µs |
|---|---:|---:|---:|---:|---:|
| PI |23.69|reference|12.24|—|1.4|
| Damped split |19.84|−4.70 to −3.00|11.24|95|15.1|
| Undamped split |18.29|−6.27 to −4.54|20.08|107|14.8|
| Damped with bin likelihood |19.85|−4.71 to −2.97|11.16|94|25.3|
| Persistence gate |22.93|−1.15 to −0.44|12.63|78|14.7|

[Full results](results/observers.csv) average per-trial sample RMSE from 7 s onward. Variation sums absolute successive changes over the run. Bootstrap intervals resample 4,000 sets of whole paired trials. They describe this synthetic scenario mixture, with no correction for multiple comparisons and no new independent timing logs. Damped error fell 16.2%, variation 8.2% (difference −1.36 to −0.66 V). Mean squared command rose slightly from 38.171 to 38.212 V². This is not evidence of energy savings. The bin variant also met both joint criteria but added computational cost without a historical prediction gain.

**Negative result on attribution.** Damped fast-state RMSE against injected equilibrium loss was 94.84 RPM versus 80.93 for an all-zero estimate. An impulse changes speed directly and has no equilibrium-offset label. Mean absolute pre-event fast estimate was 60.19 RPM even without external load. The state can be useful for feedback without measuring physical load reliably. The low-cost sign and persistence gate (65 RPM, 0.20 s) activated 13.2% of the scoring window. It used the same filter plus a timer, so it saved little computation. It increased variation by 0.39 V. Do not use it as a benefit classifier.

**Short-load diagnosis.** Across 20 short cases, damping beat PI in 14. In the other six, first-second post-release RMSE was 20.70 versus PI 19.58 and undamped 13.89. Mean signed peak above target was 9.55 versus 3.03 RPM. This supports lag in removing compensation as a contributor. Damping also slows entry. The [subgroup](results/release.csv) was selected by outcome and is descriptive. A future blinded study could separate onset and release delays, without tuning on these six cases.

## B • Coupling and experimental information

[planning.py](planning.py) retains the pure-axis fits and compares independent dead zones, rolling threshold removal, smooth relief b exp(−d/0.10) and direction-dependent residuals. Here d is normalized translation magnitude. The yaw model follows the delayed step response from the previous study. The smooth length scale is hypothetical. Directional residuals use a constant and cos(2θ), fitted only to the other three complete sessions.

| Model | Equal-session yaw RMSE °/s |
|---|---:|
| Independent axes |21.51|
| Rolling |5.69|
| Smooth threshold relief |5.37|
| Direction-dependent residual |8.21|
| Prior bilinear interaction |6.22|

The small 0.32 °/s advantage cannot establish a mechanism. Rolling contact, gain changes under load, wheel slip and synchronized measurement errors remain plausible. [Fold errors and absolute residual p95](results/mechanisms.csv) describe the observed files only. Keep both rolling and interaction plants for the trajectory ensemble. This does not cover all model uncertainty.

For normalized turn w, the sensitivity columns approximate gain, signed threshold, interaction, anisotropy and sign asymmetry using w/0.09, sign(w), wd/(0.09×0.24), sign(w)cos(2θ), |w|/0.09. The archive has rank **3 of 5**. The first three alone have rank one. A greedy design maximizes log det(XᵀX + 0.0001 I) over a finite dimensionless grid under the simulated wheel cap. Two additional independent combinations reach rank five mathematically. Eight proposed design points reduce scaled condition number to 6.62. The [design table](results/design.csv) is a sensitivity exercise, not a physical schedule. Its ranks assume valid model structure and do not guarantee measurable motion. See [future validation](SHADOW.md).

## C • Objective-specific motion planning

The inherited simulator follows a 12 in body arc through 36°. Four families use the original trapezoid, S curve, minimum-jerk polynomial and grid-constrained LP. Time stretch s transforms speed, acceleration and jerk by s⁻¹, s⁻², s⁻³. Evaluate s = 1, 1.15, 1.30. Development uses 12 random draws crossed with two plants. The three weight vectors in planning.py choose plans before the 24 new validation draws crossed with both plants. All methods share inputs per draw. Timing, measurement noise, shared supply sag, uncertain gains and pose feedback follow the [V10.3.11 model](../v10311/README.md).

The nine costs are duration/2, p90 terminal inches, p90 absolute heading degrees/4, mean path RMSE/2, peak acceleration/20, jerk/80 capped at two for ranking, saturation fraction, one minus mean unused duty divided by 0.32, and peak modeled wheel volts/4.2. Units are scaling choices. The voltage divisor is not a physical limit. The ideal trapezoid has unbounded jerk. Its finite penalty permits a speed-first comparison. Exclude it if bounded jerk is mandatory.

| Plan | Duration s | Mean / p90 endpoint in | p90 heading ° | Path RMS in | Saturated |
|---|---:|---:|---:|---:|---:|
| Speed choice, trapezoid |1.70|1.03 / 1.62|3.99|2.19|63.2%|
| S curve |1.95|0.81 / 1.31|3.82|2.00|53.9%|
| Precision choice, quintic |2.25|0.69 / 1.10|3.35|1.52|43.3%|
| LP original |2.20|1.14 / 1.72|3.65|1.25|47.3%|
| Reserve choice, LP ×1.30 |2.86|1.32 / 1.68|4.58|0.97|0%|

[Validation ranges](results/plans.csv) describe model-ensemble percentiles, not statistical guarantees. All twelve plans survive nine-dimensional dominance. Only the first three above survive on [duration versus p90 endpoint](results/front.csv). Reserve and saturation use time weighting during movement. The path statistic includes settling as in the previous study. The reserve choice kept average unused duty 0.104 with minimum simulated bus 12.00 V and peak wheel voltage 3.86 V. More time did not consistently improve endpoint error. Reserve, electrical feasibility and terminal precision are different objectives. The bus model has no measured currents or thermal calibration. Reference duration never certifies physical tracking.

## D • Complete hypothetical routines

[routine.py](routine.py) constructs a directed graph from [field.json](field.json), with poses in inches and degrees, start, three candidate scoring positions and parking. Example coordinates, action durations, rewards and success probabilities are fictional. Each edge combines a straight translation and shortest-angle turn with shared quintic progress. Use the larger speed-, acceleration- and jerk-limited duration across both axes plus 0.45 s allowance. Edge times round up to whole seconds. A 25% slow branch multiplies duration by 1.23. This planning abstraction does not collision-check or integrate wheel dynamics along graph edges.

Spin-up runs concurrently. In 100 simulated PI draws the planning-only readiness proxy (filtered speed within 50 RPM for 0.25 s) occurred at rounded seconds 5–8. This does not replace robot readiness. The graph assumes readiness persists after the first action and does not model transfer, recovery or ballistics. Each destination can be visited once. Use state (node, visited set, elapsed second). Parking yields four fictional points if on time. For each site, average over edge delay and initial readiness draws, then compare

    V(i,M,t) = max{4 Pr(park by budget), max_j E[1(end≤budget) (3 pⱼ + V(j,M∪{j},end))]}

The terminal action always offers parking. The finite acyclic recursion costs O(B n² 2ⁿ) times the outcome count for horizon B and n sites. Success affects the additive reward only. Compare direct parking and a greedy highest-success feasible destination with the dynamic policy over 1,000 common seeds per world. The DP is recomputed for each known world, so sensitivity does not establish robustness to unknown distributions.

| Hypothetical world | Greedy reward / park | DP reward / park | DP first |
|---|---:|---:|---|
| Base |7.80 / 83.3%|8.26 / 99.2%|C|
| Half success |5.50 / 83.3%|6.03 / 100%|C|
| Travel ×1.25 |6.46 / 69.7%|6.96 / 95.7%|A|

Direct parking always returned four points and parked in every draw. DP maximizes expected reward, without a hard parking guarantee. Nominal predicted reward 8.17 falls inside the sampled 95% interval 8.14–8.38. Solve time was about 0.11 ms on this desktop. [Policy results](results/policies.csv) and [example paths](results/examples.csv) are simulation only.

## E • Next gate

The [diagnostic-only proposal](SHADOW.md) describes a 40-byte record, no command authority, a bounded logging budget and future paired instrumentation checks. No integration or physical experiment was performed. Prioritize calibration of observer uncertainty and blinded release behavior before any physical proposal. Preserve alternate drive hypotheses until independently measured pose is available.
