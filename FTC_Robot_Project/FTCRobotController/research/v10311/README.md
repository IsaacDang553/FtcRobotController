# V10.3.11 • Offline estimation and motion research

13 December 2026 · [Interactive dashboard](Dashboard.html) · [Earlier study](../offline/README.md) · [Research index](../CURRENT_STATE.md)

**Decision.** Retain physical V10.3.9 at c63ab0e. Continue evaluating the two-timescale observer with damped command changes offline. It reduces average tracking error and variation together, but its short-load results and historical prediction errors do not justify deployment. Keep the simpler rolling-friction hypothesis for motion comparisons. No replacement transfer assumptions enter these tests.

## Reproduction and evidence

Run in this directory with the original Python 3.14.11 environment, using the [pinned packages](../offline/requirements.txt). For a fresh Windows command prompt environment use

    py -3.14 -m venv .venv
    .venv\Scripts\python -m pip install -r ..\offline\requirements.txt
    .venv\Scripts\python -B run.py "%USERPROFILE%\Documents\FTC-CoreHex-31552803.zip"

[run.py](run.py) imports the 7e04838 analysis modules without editing them. [base.py](base.py) redirects derived files here. The frozen reader verifies SHA-256, CRC and 414 manifest entries covering 396 CSVs and 18 bundled exports. Session selection excludes the first transfer row to match the 48.569 RPM baseline. Existing archive splits and experimental limitations still apply. Both V10.3.9 sessions are independent of the original local plant fit but have been examined before. They cannot serve as fresh final validation of an algorithm selected here.

The run regenerates the dashboard, figures, scores and local trial tables. The raw archive stays external. Clock time measurements will vary. Checks cover state transition composition, observability, inverse kinematics, recorded replay, numerical regressions, simulated command bounds, optimizer feasibility, run counts and plot creation. [report.py](report.py) can rebuild the dashboard from the results. No robot communication, Android build or live synchronization is involved.

## A • Separating fast load from slow bias

![Observer tradeoffs](results/estimation.png)

The local first-order model uses equilibrium E = K max(0,u−V₀). Add a slowly varying offset b and decaying load d in equivalent equilibrium RPM. With T = 0.55 s, τ = 2.584878 s and observed speed y, the assumed continuous equations between samples are

    τ r′ = E + b + d − r       b′ = 0       d′ = −d/T       y = r + noise

For measured interval h, set a = exp(−h/τ), l = exp(−h/T). Integrating the decaying input against the speed response gives c = T(a−l)/(τ−T). The deterministic update is

    r⁺ = a r + (1−a)(E+b) + c d
    b⁺ = b
    d⁺ = l d

The stochastic model adds approximate discrete process covariance h diag(400,9,90000). This is a tuning assumption. Measurement variance is 169 RPM². In [estimate.py](estimate.py), the single-bias alternatives set fast uncertainty to zero and use bias variance rates 9, 225 or 90000. Scalar Kalman variants fix both offsets. With H = [1,0,0], covariance prediction is FPFᵀ + Q, correction gain is PHᵀ/(HPHᵀ+R) and error propagation is (I−GH)F.

The determinant of stacked H, HF and HF² is (1−a)c(l−1). Positive h gives formal observability but short intervals make the bias and fast load hard to separate. On the two [recorded sessions](results/replay.csv), median local condition numbers were about 77.5 for two states and 2,046 for three. Split-filter maximum error transition spectral radius was 0.9961 or less. End-to-end product norms were 0.710 and 0.704. These finite-record checks do not guarantee stability under arbitrary switching or closed-loop robustness.

| Predictor | Session 1 RMSE | Session 2 RMSE | Nominal 95% coverage |
|---|---:|---:|---:|
| Scalar KF |18.55|18.53|88–89%|
| Single bias |18.33|18.04|91–92%|
| Two disturbance states |19.42|19.07|90–92%|
| Fast single bias |20.26|19.88|90–91%|

These are one-step raw RPM errors over 220 predictions with actual timestamps. The single bias is stronger here than the split model. The latter's two offsets cannot establish a physical cause or prove a ball exit. A constant load and equilibrium calibration error are observationally indistinguishable without extra information.

### Simulation design

[study.py](study.py) screens 19 policies over 60 shared scenarios each. For seeds 0–11, run fixed 65 ms, recorded intervals, recorded intervals with delayed observation, delayed quadratic plant, and recorded intervals without quantization. Two timing traces supply 310 interior rows each. Cycle-end age is a stress proxy clipped to 95% of the interval. A sensor observes the plant h−age after the previous decision. The timestamp variant propagates the preceding command for the previous age, then the current command to the sensor timestamp. This approximates timing and lacks true encoder acquisition timestamps.

Inputs include ±4% gain, ±8% time constant, 12–13.5 V, shared 4 RPM Gaussian noise, and 300/7 RPM quantization except in the continuous case. Seed modulo three selects no load, −350 equilibrium RPM for 2 s, or −650 for 0.55 s beginning near 9 s. The alternative plant uses the previous nonlinear drag fit with its exact Riccati flow. It provides structural variation but shares calibration data with the reference model. This protocol differs from the earlier instantaneous RPM impulses. Comparing percentages across studies would confound load shape and operating conditions.

Scores use mean per-trial true RPM RMSE from 7 s to about 16 s, unweighted sample mean u² as effort proxy, and total absolute successive voltage changes over the whole trace. Effort omits current and cannot estimate electrical energy. The disturbance columns score the sum of estimated offsets and the fast component separately against injected load, using zero for absent estimates. The sum includes model mismatch, so its error measures attribution failure as well as estimation noise. No modeled RPM stops occurred. The simulator retains the PI ceiling and simulated RPM checks. It cannot qualify current, temperature, watchdog, battery or mechanical protections.

### Pareto results and confirmation

[Screening table](results/scores.csv) flags policies for which none is at least as good on all five objectives and strictly better on one. Objectives minimize RPM error, mean square voltage, variation, total offset error and median compute time. Very small effort and timing differences make membership unstable. Inspect tradeoffs directly. Timings are desktop Python per decision including estimation, excluding plant and I/O. The fixed-size Kalman covariance uses dense matrix arithmetic. MPC takes O(horizon × candidates) operations and storage.

| Screening policy | RPM error | V² | Total variation V | Total offset error RPM | Median µs |
|---|---:|---:|---:|---:|---:|
| PI |19.54|37.64|11.89|110.08|1.6|
| Single bias |17.69|37.66|14.40|137.16|14.1|
| Split |15.24|37.65|20.60|113.92|14.4|
| Split, 90 ms damping |16.01|37.65|14.23|115.13|14.5|
| Split, 200 ms damping |17.13|37.65|11.10|115.41|14.5|
| RLS, 8 s |17.56|37.66|14.43|140.28|12.9|
| MPC, 12 samples |17.34|37.63|13.54|136.27|46.5|

The split filter alone lowered fast-state load RMSE to 97.47 versus 110.08 for the zero estimate. Its total offset estimate remained worse than zero. Estimated correction is clipped at ±0.1 V. Smoothing that correction alone gave 18.59 RPM and 13.81 V. Damping the complete requested command above 2100 RPM using weight 1−exp(−h/D), then reapplying the original upper bound, produced the better tradeoff. The damping changes simulated response in both directions. Electrical and rapid shutdown behavior have not been validated.

[confirm.py](confirm.py) freezes six comparisons for seeds 100–147. Each uses the same delayed measurements and both plant families, yielding 96 cases per policy. Bootstrap 3,000 draws of whole seeds, keeping plant pairs together. [Confirmation intervals](results/confirm.csv) quantify scenario sampling uncertainty under these assumptions. The two timing logs are reused. Real-world generalization uncertainty is larger.

| Policy | Linear / nonlinear RPM | Mean RPM | Variation V | 95% paired RPM difference vs PI | Wins / 96 |
|---|---:|---:|---:|---:|---:|
| PI |19.54 / 15.31|17.42|14.13|reference|—|
| Damping alone |21.82 / 16.97|19.40|9.36|+1.43 to +2.50|19|
| Single bias |18.61 / 14.92|16.77|15.55|−1.44 to +0.12|56|
| Split, 200 ms |18.53 / 14.58|16.56|12.39|−1.36 to −0.40|53|
| Split, 90 ms |17.28 / 13.53|15.40|16.50|−2.64 to −1.41|74|
| MPC, 12 samples |17.65 / 17.36|17.50|13.99|−0.79 to +0.93|46|

The 200 ms candidate lowered mean error 5.0% and variation 12.3% (paired variation difference −2.34 to −1.13 V). Its mean square voltage rose slightly from 37.631 to 37.642 V². Grouping results/paired.csv by seed modulo three gives PI → damped split errors of 3.57 → 3.31 RPM unloaded, 26.65 → 23.89 sustained and 22.05 → 22.48 short. It is primarily a sustained-load result. Timestamp correction gave nearly unchanged screening error (17.74 versus 17.69). No reason emerged to add its complexity yet.

## B • Adaptive and predictive diagnosis

[Excitation study](results/excitation.csv) estimates the offset and local slope of a known perturbation (40 RPM, 30 RPM/V) using regressor (1−a)[1,u−6.05]. Forgetting multiplies prior covariance by exp(h/memory). With constant input the information matrix has rank one. At ±0.04 V its smallest eigenvalue is 0.000296 versus 0.04625 at ±0.5 V over 300 samples. The table records estimates at 75 and 300 samples for 162 synthetic runs. An ideal unquantized wide-input case with 2 s memory reached 29.97 RPM/V. With rounding and 4 RPM noise the six-seed mean slope became 124.11, 83.71 and 36.43 for 2, 8 and 80 s memory. At 16 RPM noise even the 80 s result fell to 17.77. Errors in consecutive measured speeds are correlated. Short memory can fit quantization artifacts. Closed-loop RLS uses only the offset trim. Its tracking result cannot validate recovered physical parameters.

Scalar KF process variance rates 25, 400 and 6400 yielded 35.38, 22.67 and 19.65 RPM. Greater process variance allows rapid correction but raises variation from 8.70 to 13.62 V. The high-Q predictor also worsens archived one-step error relative to nominal. Low process noise can mask real load changes. Optimizing speed prediction alone does not optimize feedback.

Constrained MPC holds one ramp target per candidate, penalizes first-step change and discards trajectories predicted to reach 2350 RPM. It replans with the original first-step voltage and rise ceiling. At 65 candidates, 12/24/48 samples yielded 17.34/25.32/36.48 RPM and upper-limit occupancy about 35/31/23%. Increasing 24-step resolution to 257 candidates gave 25.14 RPM at 68 µs versus 49.9 µs. Horizon and restricted control shape matter more here than grid refinement. The shorter horizon benefits the linear model but loses to PI on the nonlinear confirmation plant. Constraint occupancy includes startup. These observations do not isolate an independent causal effect of actuator bounds. No limits were relaxed.

## C • Coupled mecanum identification

![Coupled motion](results/motion.png)

[coupled.py](coupled.py) first fits pure delayed responses using 30 translation and 24 rotation pulses. The forward channel uses voltage-adjusted command dV/13 and other axes use duty, following the [earlier whole-session validation](../offline/README.md). In each axis, steady speed is sign(d) g max(0,|d|−b). Acceleration follows (steady−speed)/τ after delay. Gains, thresholds and time constants include floor, tire and sensing effects. A voltage-dependent response cannot identify motor torque independently.

For normalized body command (x,y,w), wheel rows FL, BL, BR, FR are (1,−1,−1), (1,1,−1), (1,−1,1), (1,1,1). Since MᵀM=4I, inverse mixing is Mᵀ/4. Largest absolute mixed-versus-logged wheel duty difference was 0.000025. Rotating logged field velocity by negative yaw produces body velocity. This checks the command convention. Actual wheel slip and geometric turn radius remain unknown.

For the [four whole coupled sessions](results/coupled.csv), compare independent axes, a rolling model removing the turn threshold while translating, and a residual interaction proportional to norm(x,y) w with a coefficient per output and each axis's delayed step response. Refit the interaction on the other three sessions. Scores below are square roots of mean squared session RMSE.

| Model | Longitudinal in/s | Lateral in/s | Yaw °/s |
|---|---:|---:|---:|
| Independent |0.681|0.640|21.51|
| Rolling |0.681|0.640|5.69|
| Interaction |0.851|0.617|6.22|

Rolling yaw errors range 2.21–10.11 °/s. This is an exploratory hypothesis prompted by prior residuals. Every coupled session uses translation magnitude 0.259259 and turn magnitude 0.090741. Columns w, norm(x,y)w and sign(w) have rank one. Existing data can constrain signed response at this operating point but cannot distinguish a new gain, friction relief or a bilinear law. The signed lateral effect is weak. Future independent measurements would need varied translation speeds, turn magnitudes, battery levels, directions and external pose truth. No physical work was started.

## D and E • Joint simulator and constrained trajectories

[route.py](route.py) combines delayed body velocities, integrated pose, PI flywheel, measurement errors and a shared bus. Each axis updates by exponential relaxation toward its coupled equilibrium. Pose integrates the rotated constant body twist over each recorded interval. A hypothetical sag law uses open voltage minus a coefficient times the sum of flywheel duty and mean absolute wheel duty. Both mechanisms see the resulting bus. This is a sensitivity model without identified winding currents, battery resistance or thermal dynamics.

The 12 in reference arc turns 36°. With curvature κ = π/60 rad/in, pose is (sin(κs)/κ, (1−cos(κs))/κ, κs). The translation command inverts the fitted dead zone and gain. Turn feedforward uses the rolling hypothesis. Feedback adds body-forward position and heading corrections during the reference. It has no terminal correction or explicit cross-track loop. Arc trials begin after 8 s of simulated spin-up and include about 0.8 s settling. Tracking and clipping statistics include settling.

Each of eight variants uses 16 paired draws across rolling and interaction plants. Synthetic 12.5–13.4 V supply, sag coefficient 0.2–0.85, ±9% common gain, ±15% turn gain, timing records, 0.025 in position noise, 0.01 in quantization and 0.003 rad heading noise are assumptions. The two models differ substantially at low commands. Applying voltage scaling to all simulated axes extrapolates the pure-pulse fits.

The trapezoid uses 10 in/s and 20 in/s². [Earlier analytic profiles](../offline/motion.py) provide an S curve and minimum-jerk quintic with a further 80 in/s³ bound. For the constrained linear program, maximize Σv Δt over a 40 ms grid with zero endpoint speed and first difference, bounded first and second differences and velocity cap

    min(10, (0.32 × 11.8/13 − b_forward)/(1/g_forward + 3/g_turn)).

Search increasing grid durations, then scale the first feasible area to 12 in. This reserves nominal feedforward wheel duty at an assumed 11.8 V. It does not reserve feedback headroom. Jerk is discrete for the LP and unbounded at ideal trapezoid switches. The LP solves a discretized reference problem, without guaranteeing continuous jerk or feasibility for the full dynamical plant.

| Profile | Time s | Peak accel / jerk | Mean endpoint in, open → feedback | Feedback heading RMS ° | Feedback clipping |
|---|---:|---:|---:|---:|---:|
| Trapezoid |1.70|20 / ∞|1.32 → 0.95|2.65|41%|
| S curve |1.95|20 / 80|1.26 → 0.75|2.47|37%|
| Quintic |2.25|13.69 / 63.21|1.12 → 0.69|2.36|31%|
| LP |2.20|19.79 / 79.15|1.09 → 1.20|2.46|33%|

[Route results](results/routes.csv) include endpoint p90, tracking RMSE, maximum wheel voltage and minimum modeled bus. The LP eliminated nominal clipping without feedback but had 10.7° heading RMS. With feedback it had the lowest path RMSE (1.24 in) yet larger final error. The quintic was best for final position (p90 1.10 in). Sample planning costs were about 0.04, 1.52, 0.28 and 31.3 ms respectively, each one desktop call. The minimum simulated bus was 12.05 V and peak wheel voltage about 4.22 V. Neither quantity establishes electrical feasibility.

## Next offline experiments

1. Test blinded load shapes and clustered delay bursts. Compare bias-only, split and fixed PI against an independent family of friction and sag models. Prioritize worst-case recovery and false load attribution.
2. Test quantized likelihoods and errors-in-variables estimation before interpreting any recursive slope as a motor parameter.
3. Optimize tracking with feedback reserve and terminal pose cost across both coupling hypotheses. Report sensitivity to the unresolved low-speed turn law before selecting a trajectory.
