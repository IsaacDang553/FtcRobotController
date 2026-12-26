# Offline dynamics notebook • 13 December 2026

[Open the comparison charts](Comparison.html) · [Research index](../CURRENT_STATE.md)

Keep V10.3.9 at c63ab0e as the physical reference. The strongest next study is a shadow disturbance estimator, with separate validation of uncertainty under changing load. All policies here act only on numerical states. Transfer design stays deferred. No SDK, ADB, networking or live data writer is involved.

## Rebuild

Use Python 3.14.11 from this directory in a local virtual environment. From Windows Command Prompt run

    py -3.14 -m venv .venv
    .venv\Scripts\python -m pip install -r requirements.txt
    .venv\Scripts\python -B run.py "%USERPROFILE%\Documents\FTC-CoreHex-31552803.zip"

The path argument is optional. [data.py](data.py) verifies the exact snapshot digest, ZIP CRCs and all 414 manifest hashes. Inventory covers 396 CSV files with 25,915 records. The 18 bundled exports are checked without counting their contents again. Different experiments have different inputs and response variables. Each analysis selects its own compatible trials. Keep results separate from Lab Sync. The runner replaces derived tables and plots in results only. Time benchmarks vary. Seeds are fixed for bootstrap and simulation. Run without Python optimization so assertions stay enabled.

The full numerical and plotting run passed on December 13. View [identification](results/identification.png), [control](results/control.png) and [motion](results/motion.png). The standalone HTML and timing table below preserve the first numerical benchmark. Median PI and MPC time on rerun rose to 1.4 and 63.1 µs. The numerical scores repeated. Windows blocked the optional report.ps1 builder under its script policy. It is unnecessary for the Python workflow. The runner checks archive identity, splits, PI replay, RMSE, command bounds, startup, kinematic inversion and jerk profiles. Per-sample and session CSVs are regenerated locally and excluded from Git. No Android build is needed for these isolated Python files.

## A • Identification

[spin.py](spin.py) uses the first raw speed as the initial state. For interval h ending at sample i, set u = prior duty × current battery voltage, a = exp(−h/τ) and E = K max(0,u−V₀). Integrating dr/dt = (E−r)/τ at constant input gives rᵢ = a rᵢ₋₁ + (1−a)E. Minimize the sum of squared raw RPM residuals over whole simulated trajectories. Only the first observation initializes each run. The scalar recurrence takes constant work and memory per step. These voltages approximate motor input and do not measure terminal voltage.

Keep up to eight seconds, drop the final row without transfer, require ≥20 samples and peak ≥2100 RPM. Session ledger (generated locally as `results/sessions.csv`) lists exclusions. Seven qualifying V10.3.7/8 trials train the model. Both V10.3.9 sessions are withheld. The supplied reference numbers use rows strictly before the first positive transfer command. Both conventions are recorded in [sensitivity](results/sensitivity.csv).

| Selection | Train / test rows | K RPM/V | V₀ V | τ s | Test RPM RMSE |
|---|---:|---:|---:|---:|---:|
| Before command |432 / 222|558.405857|2.012864|2.584878|48.569|
| Through command, refitted |439 / 224|559.084288|2.022768|2.579260|48.277|

The strict result includes two initialized zero residuals. Omitting them gives 48.789. The reported K differs by 0.000007. Historical rounded parameters reproduce 115.544, full source precision gives 115.600. Retrospective (411.011, 0.973, 2.582) gives **104.906**. The reported 104.761 remains unresolved. Preserve the discrepancy pending exact provenance.

| Model | Pooled leave-one-session-out | Test 1 | Test 2 | Pooled test RPM |
|---|---:|---:|---:|---:|
| Historical rounded, fixed |152.75|119.48|111.54|115.54|
| Retrospective, fixed |141.44|108.88|100.85|104.91|
| Local |26.77|43.43|53.14|48.57|
| No friction offset |49.25|58.05|66.45|62.43|
| Quantization interval loss |26.84|45.65|55.40|50.80|
| Quadratic drag |26.55|42.15|51.78|47.26|

[Models](results/models.csv) and folds (generated locally as `results/folds.csv`) include previous voltage (48.895), midpoint (48.730), recorded dt (48.569) and new duty (48.593). A similar score cannot establish alignment. Prior duty respects the write order. The offset captures an effective dead zone. Its physical origin remains uncertain. Quadratic drag adds −c r²/2250 to the right side of τr′ = E−r. Factoring the polynomial about its stable root gives the exact Riccati update in spin.py. Its extra parameter shifts K to 638 and τ to 3.22 s for just 1.31 RPM improvement. Keep the simpler model as reference. Repeated comparison makes the two holdouts exploratory for future selection.

Across 300 whole-session bootstrap refits the central 95% ranges are K 549.2–566.7, V₀ 1.914–2.095, τ 2.528–2.637. Correlation of K and V₀ is 0.897. The log-parameter Jacobian condition number is 42.5. The equilibrium combination V₀ + 2250/K spans 5.986–6.080 V. These intervals describe sensitivity to seven sessions and omit systematic alignment and hardware uncertainty. In 12 completed older FlywheelID trials using positive applied duty and contemporaneous voltage, mean per-session RMSE is 31.09 historical versus 87.86 local. Two aborts remain inventoried. The older data overlap historical calibration. This is a domain check, not independent validation of that calibration.

## Estimation and synthetic control

[control.py](control.py) replays V10.3.9 PI from zero with logged dt and 120 ms exponential smoothing. Maximum absolute duty difference was zero in both selected trajectories. This validates the pre-transfer numerical path only. Changing a controller would change later measurements, so evaluate counterfactual feedback only in simulation.

At 300/7 RPM spacing, uniform rounding suggests SD 12.37 RPM. Adopt 13 RPM as an assumed observation SD. The quantization loss ignores residuals inside ±half a bin. The Kalman predictor augments RPM with a drifting equilibrium offset b, using transition rows [a,1−a] and [0,1], input [(1−a)E,0], measurement [1,0] and process covariance h diag(400,225). Set b and its variance to zero for the scalar filter. Propagate covariance as FPFᵀ+Q, compute gain P[:,0]/(P₀₀+R), then add gain times innovation. The bias is weakly visible at small h. Full-session innovations (generated locally as `results/innovations.csv`) exclude terminal samples. A transient can reflect sampling, voltage error or load. It cannot independently establish an exit.

Recursive least squares models next-step residual with regressor (1−a)[1,u−6.05] above threshold. Inflate covariance by exp(h/8), update with residual variance 2×13². Correlated measurement errors and narrow input variation can bias the slope. Both adaptive trims use only negative estimated offset divided by K, clipped to ±0.1 V. Two-state estimation has constant memory and quadratic covariance update cost in state dimension for these sparse transitions.

Across 220 one-step predictions (generated locally as `results/predictors.csv`), raw persistence scored 34.673 RPM, holding the baseline smoothed value 63.047, measured-state plant 23.131, scalar Kalman 18.540, augmented observer 18.185 and RLS 23.360. These scores use fresh observations every step. Nominal 95% observer intervals covered only 91.36%. Calibrate residuals by session and operating phase before trusting confidence estimates.

Paired trials (generated locally as `results/counterfactuals.csv`) use three paired K/τ scales (0.96/1.10, 1/1, 1.04/0.90), 65 or 106 ms steps, 12.4 or 13.5 V, losses of 0, 120 or 300 RPM near 10 s and four common noise seeds. Each runs up to 15 s with 4 RPM Gaussian noise before rounding. The score averages per-case true-speed RMSE from 7 s toward 2250 RPM. Total variation sums absolute voltage changes. Mean squared voltage is a proxy only.

| Policy | Mean RPM | 10–90% of cases | Variation V | Desktop median / p95 µs |
|---|---:|---:|---:|---:|
| PI |38.38|3.11–91.76|11.29|1.0 / 1.2|
| PI using Kalman speed |41.34|2.98–96.66|9.82|10.3 / 11.3|
| PI + observer trim |35.72|2.65–86.58|14.17|11.9 / 13.4|
| PI + RLS trim |35.77|2.69–86.58|14.52|11.2 / 12.4|
| Ramp MPC |42.24|8.49–87.61|9.30|44.9 / 52.3|

MPC enumerates 65 target voltages over 24 predicted samples, minimizing average squared tracking error plus 30 times the first squared voltage change. It enforces first-step PI ceiling, rise, duty, voltage and predicted RPM constraints, then replans. Constant first-input prediction stalled below the dead zone. Ramp prediction fixes that startup failure. Work and array storage scale with candidates × horizon. Horizon duration changes with sample rate. This restricted family cannot establish the optimum of general MPC.

All 720 completed without modeled RPM stops. No simulation verifies electrical, thermal, stale-data, mechanical or real-time safety. Python timing excludes I/O. The observer trim improves mean error 6.9% with 25% more voltage movement. For no impulse, PI versus observer is 8.92 versus 4.72 RPM. For 300 RPM impulses it is 78.69 versus 77.30. The benefit is predominantly steady regulation. RLS is effectively tied. No evidence here warrants physical gain changes.

## B • Drivetrain

[drive.py](drive.py) inventories 154 populated RobotLab files and six header-only files. All modes and terminal outcomes remain in robotlab.csv (generated locally as `results/robotlab.csv`). The last active peak wheel duty before motion detection is a breakaway proxy affected by ramp rate and detection delay. Across 59 ramps, mean proxy ranges from 0.127 at 180° to 0.207 at 135°. Six rotation ramps end at absolute 0.10–0.12. Existing V7 movement floors include operating margin and serve a different purpose.

Regress on 1, cos θ, sin θ, cos 2θ, sin 2θ, cos 4θ and optionally centered voltage. Leaving one session out gives duty RMSE 0.03403 global, 0.02332 octants, 0.02244 harmonics, 0.01605 harmonics plus voltage. Conditional slope −0.01574 duty/V may include run-order effects. Only eight directions constrain interpolation.

For 30 translation and 24 rotation pulses, project velocity along command and fit g max(0,d−b)(1−exp(−max(0,t−delay)/τ)) with equal session weights. The voltage alternative scales d by mean active battery/13, which requires the trial's voltage record. The instantaneous reference fits final three-sample means. [Whole-session and power-level holdouts](results/drive_models.csv) use the same folds per method.

| Axis | Instantaneous | Delayed duty | Delayed voltage | Best power-level holdout |
|---|---:|---:|---:|---:|
| Forward in/s |4.068|1.622|0.786|0.756|
| Left in/s |2.329|0.437|0.451|0.502|
| CW °/s |12.589|2.869|2.877|3.346|
| CCW °/s |13.442|3.020|3.067|3.577|

Median peak finite-difference accelerations are 55.9 and 37.6 in/s², 143.9 and 283.5 °/s² respectively. Differentiation amplifies noise. The 13 twelve-inch endpoints give forward (7) and left (6) radial RMS 0.543 and 0.450 in. Mean along/cross errors are (+0.448,−0.110) and (+0.210,−0.355) in. These are logged pose estimates without external truth. Four coupled pulses give translation RMSE 0.25–1.14 in/s but turn RMSE 15.18–25.71 °/s. Turn command near 0.091 lies below pure calibration. Coupling and extrapolation cannot be separated with these four trials.

## C • Modular twin and motion

[twin.py](twin.py) separates voltage response, sensing, disturbance input, chassis and pose. Mecanum mixing uses rows (1,−1,−1), (1,1,−1), (1,−1,1), (1,1,1) for FL, BL, BR, FR. Orthogonal columns give inverse Mᵀ/4. Normalize peak wheel duty, scale by battery/13, delay each axis and integrate constant body twist using midpoint heading and sinc(ωh/2). Turn inputs are normalized. Physical wheel geometry, reversals, slip, battery sag and coupled dynamics remain uncertain. Drive fits use duty with a hypothetical 13 V reference. Negative translation symmetry is assumed. No transfer or projectile model is active.

[motion.py](motion.py) compares minimum integrated squared jerk for fixed duration, x/L = 10s³−15s⁴+6s⁵, with a time-minimizing scalar S curve under symmetric rest-to-rest speed, acceleration and jerk bounds. Peak derivatives give quintic duration max(1.875L/V, √(10L/(√3 A)), ∛(60L/J)). Integrate jerk segments +J,0,−J,0,−J,0,+J. Peak speed is J tⱼ(tⱼ+tₐ), distance without cruise is peak speed × (2tⱼ+tₐ). Solve for shorter acceleration phases when cruise cannot be reached. Both use constant work per evaluation.

For a hypothetical 12 in move with V=10, A=20, J=80 in successive inch/second units, the acceleration-only bound is 1.70 s, S curve 1.95 s and quintic 2.25 s. These are reference durations. The route adds 8 in left and 45° CCW with 0.8 s settling per leg. [36 simulations](results/routes.csv) compare clipped inverse V7 speed knots against b+speed/g for translation, using identical turn inversion. This isolates feedforward and omits V7 feedback. At nominal gain and 13 V the S curve ends 0.326 in off with lookup and nearly exactly with matched inversion by construction. Across 12–14 V and ±10% gain the worst errors reach 4.55 and 4.26 in. The matched model advantage cannot validate real precision. Low speeds extrapolate below pulse calibration. Profile bounds apply to the reference, not actual wheel jerk.

## Next computational work

1. Replay archived timing jitter and correlated voltage errors across all policies. Compare a slow bias state against a short impulse state and recalibrate innovation intervals by session.
2. Compare model families across older operating regimes with nested session splits. Freeze selection criteria before interpreting further holdout improvements.
3. Fit bounded cross-axis terms and evaluate leave-one-coupled-session-out errors. Compare robust route tracking with the full archived feedback law. Separate model uncertainty from synthetic encoder noise and account for actuator delay before claiming trajectory feasibility.
