# Mathematical models and parameter provenance

[V10.3.12](v10312/README.md) derives the observer transition, bin-conditioned
measurement update, sensitivity design, trajectory objectives and finite-horizon
recursion. Field coordinates, readiness proxy and success probabilities are
hypothetical and separate from the operating controller.

[V10.3.11 derivations](v10311/README.md) cover irregular-interval augmented estimation,
observability, recursive excitation, coupling identifiability and discrete trajectory
optimization. The shared-bus law is hypothetical. The deployed model remains unchanged.

See the [offline derivations](offline/README.md) for exact discrete propagation,
quadratic drag, session bootstrap, Kalman and recursive estimation, constrained
prediction, directional drive models and jerk-limited motion. All fits remain local
to the research environment.

[Notebook](CURRENT_STATE.md) · [Numerical replay](EXPERIMENTAL_FINDINGS.md) · [Research agenda](FUTURE_RESEARCH.md)

## Effective-voltage model of unloaded speed

Let r be encoder speed in RPM, t seconds, Vb measured battery volts and d the
dimensionless duty command. Approximate applied voltage by u = d Vb. This omits
driver losses, current limiting, winding temperature and intra-sample voltage sag.
Assume acceleration is proportional to the difference from an empirical
equilibrium R(u) = K max(0,u − V₀). Thus

    τ dr/dt + r = R(u)
    r(t+Δt) = R + (r(t) − R) exp(−Δt/τ)

The second line follows by integrating d(r−R)/(r−R) = −dt/τ at constant u.
At one time constant the response covers 1−exp(−1) ≈ 63.2% of the gap.
K has units RPM/V, V₀ is a fitted voltage intercept and τ is in seconds.
With positive equilibrium the inverse is u = V₀ + r/K. This is an effective
input-output model. Neither V₀ nor τ uniquely identifies friction, resistance or inertia.

| Parameter set | K | V₀ | τ powered | Evidence and limitations |
|---|---:|---:|---:|---|
| Historical Java constants | 420.71446446 | 1.06319777 | 2.67401069 | [IdentifiedFlywheelPI](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/advanced/IdentifiedFlywheelPI.java). Original exact fitting cohort and loss unconfirmed. |
| Reported retrospective | 411.011 | 0.973 | 2.582 | Team-supplied rounded fit to 14 FlywheelID records. Improvement unverified under [matched replay](EXPERIMENTAL_FINDINGS.md). |
| Separate four-parameter artifact | 431.331953 | 1.237814 | 2.523118 | [Saved 12-trial result](../analysis/refined_model.json) also gives 7.479507 s zero-duty coast. Highest observed RPM 2057.143, so 2250 is outside this dataset. |

[fit_models.py](../analysis/fit_models.py) models driven and coasting intervals separately,
averages adjacent battery readings, filters for complete finite trials and minimizes robust
soft-L1 residuals divided by √(samples per trial). The saved artifact lists mean fit and
holdout errors 35.915 and 40.260 RPM. These figures are archived outputs, not rerun here.
[fit_model.py](../analysis/fit_model.py) also tries local derivative regression over
smoothed windows and a driven trajectory fit. Distinguish these objectives. Use separate
sessions for holdout, preserve input alignment, and stratify by load and battery.

## Steady-state feedforward and voltage regulation

At steady state dr/dt ≈ 0, so model the required volts as a + br.
[fit_feedforward.py](../analysis/fit_feedforward.py) selects stable ModelPI and Encoder89
runs, averages the final second of drive and fits volts versus measured RPM by least
squares. The [20 trials](../analysis/steady_state_trials.csv) support a historical
a = 1.08536695 V and b = 0.00240212 V/RPM. The local saved report gives 0.04433 V
leave-one-trial-out and 0.05479 V leave-one-speed-out RMSE. The script rewrites the
table, so run a copy on a frozen input when reproducing. The extra 0.03231 V in
[VoltageHoldPI](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/advanced/VoltageHoldPI.java) is a distinct trim, not the regression
intercept. At 2250 RPM the total is about 6.522 V.

### V10.3.7 and V10.3.8 stationary control

[Routine](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/advanced/HomeShotRoutine.java) converts velocity counts/s to RPM by
multiplying by 60/28. A 20-count/s increment would give 42.857 RPM, consistent with
recorded values. The conversion alone cannot establish the hardware sampling mechanism.
For interval h seconds and nonnegative input, the exact first-order filter update is

    f ← f + (1 − exp(−h/0.12)) (max(0,r) − f)
    e = 2250 − f
    C = 0.006 e − 0.004 max(0,r − max(2250,f))
    U = max(0, min(6.65, 0.56 Vb, 6.65 − 0.012 max(0,max(r,f)−2250), previousV + 6h))
    requestedV = clip(6.05 + C + I, 0, U)
    duty = requestedV / Vb

The filter comes from integrating 0.12 df/dt = max(0,r) − f. Dividing by supply
voltage seeks constant effective input until saturation. C and I are volts. The raw
term responds before the filter settles. The rise bound is 6 V/s.
[HomeLabVoltageController](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/advanced/HomeLabVoltageController.java) proposes
I + 0.0005 e h inside ±100 RPM, clipped to ±0.20 V. Outside that band an opposing
integral decays by exp(−h). Accept a proposal if unsaturated or if error drives
back toward the allowed range. These are provisional design choices, not fitted
physical constants. [ControllerCheck](../validation/ControllerCheck.java) uses an
approximate 685 RPM/V plant and artificial 120 RPM disturbances, distinct from
the historical fits. Validate with time-aligned loaded measurements before retuning.

## Planar motion and calibration

For forward and left increments (inches), positive counterclockwise heading θ
(radians), rotate the robot basis into the field. Its columns are the forward
and left unit vectors. For a small step with constant heading,

    Δx = cos θ Δforward − sin θ Δleft
    Δy = sin θ Δforward + cos θ Δleft

For rotating steps [endpoint_basis](../analysis/fit_models.py) integrates that rotation.
For heading increment w, use S = sin(w)/w and C = (1−cos(w))/w, with limits 1 and 0.
The step map is R(θ) [[S,−C],[C,S]]. Convert signed ticks by 19.894367218017578
ticks/mm and 25.4 mm/in. The two lever-arm corrections are linear in w, giving
endpoint q + A o for offset vector o in mm. Fit independent measured endpoints
with robust least squares, at least four qualifying turns, rank two and condition
number ≤30. Check held-out rotations and translations. These are script criteria.
[Pinpoint defaults](ARCHITECTURE.md) remain unvalidated by independent ground truth.

[CalibratedDynamics](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/CalibratedDynamics.java) and [V7 notes](../V7_README.txt)
attribute the following empirical approximations to `LabExport-76372028.zip`.
Linear interpolation uses y = y₀ + (y₁−y₀)(p−p₀)/(p₁−p₀) between command knots.
At p = 0.14, 0.20, 0.26, 0.32 the forward speeds are 4.963, 8.795, 12.665, 17.856
in/s and left speeds are 2.097, 6.009, 9.438, 14.015 in/s. These are pulse speeds.
Octant floors starting forward are 19, 24, 21, 24, 17, 23, 21, 24 percent.
They include engineering margins above measured breakaway.

Coast fits use d = av + bv² from speed at cutoff to settled displacement. The
linear term resembles delay and the quadratic term resembles braking distance
from v² = 2ad under constant deceleration. This analogy does not identify friction.

| Axis | a (s) | b (s²/in or s²/degree) | Speed clamp |
|---|---:|---:|---:|
| Forward | .05512468 | .00072064 | 18.112346 in/s |
| Left | .02588516 | .00202924 | 14.068937 in/s |
| Negative turn | .00851509 | .00025552 | 68.888204 deg/s |
| Positive turn | .01242382 | .00020185 | 69.060443 deg/s |

Other translation directions use the larger proxy. Added stopping margins are
heuristics. Original fit residuals and cross-surface generalization remain open.
Use independent tape/heading measurements before changing geometry or braking.
