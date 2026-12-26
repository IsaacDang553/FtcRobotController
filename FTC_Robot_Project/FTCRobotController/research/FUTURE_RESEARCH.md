# Research questions and promotion criteria

[Notebook](CURRENT_STATE.md) · [Roadmap](ROADMAP.md) · [Models](MATHEMATICAL_MODELS.md)

Each item is a proposal. Compare with the simplest existing baseline on independent trials.
A larger model needs lower held-out error or a demonstrated operational benefit.

For an independent transfer velocity and displacement controller, follow the
[hardware-specific design and approval gates](HARDWARE_CHARACTERIZATION.md).
Do not pool Core Hex and prospective direct-drive HD Hex calibrations.

| Phase | Candidate approach | Evidence needed |
|---|---|---|
| V11 loaded dynamics | Compare distance tables with constrained trajectories. Examine encoder displacement, RPM loss, exit delay and readiness recovery. | Independently observed exits, measured range, orientation, ball condition, validated speed scale, confidence intervals and held-out distances. |
| V12 motion | Derive wheel velocity from body twist, compare trapezoidal and jerk-limited profiles with existing motion and bounded coast. | Endpoint error, cross-track error, slip, current and completion time by direction and surface. |
| V13 aiming | Calibrate camera intrinsics and camera-to-robot transform before using AprilTags for heading and range assistance. | Known target poses, visibility, lighting, latency, misses and a manual baseline. |
| V14 localization | Compare Pinpoint plus Hub yaw with delayed pose corrections on SE(2), then covariance-weighted or extended Kalman estimates if needed. | Independent ground truth, uncertainty calibration, timestamp alignment, drift and failure recovery. |
| V15 power | Compare an empirical sag curve with a source-resistance model and limited thermal state estimation. | Synchronized current and voltage, idle and loaded segments, external temperature data and validation across batteries. |
| V16 strategy | Compare fixed routes with graph search or dynamic programming over time, location and possession. | Measure action-duration distributions, failure rates and expected score including parking and recovery. |
| V17 digital twin | Combine calibrated drive, voltage, flywheel and sensor models. Propagate residual distributions through complete routines. | Hold out whole sessions. Check prediction intervals, failure frequencies and extrapolation outside training conditions. |
| V18 integration | Coordinate localization, perception, motion, power and decisions through small Blocks interfaces. | Compare driver workload, timing, fault containment and scoring reliability with independent modules. |

## Hypotheses that require new measurements

- With angular speed ω = 2πr/60 rad/s, rotational momentum balance gives
  J dω/dt = Tmotor − Tfriction − Tball, torques in N·m and J in kg·m².
  The drop in rotational energy is J(ωbefore²−ωafter²)/2 joules. Motor work and
  friction during contact prevent equating this directly with ball energy.
  The unloaded time constant alone cannot separate J from damping. Obtain independent
  inertia or torque constraints and synchronized contact timing before fitting.
- For a tentative source model, Vloaded ≈ Voc − I R. Estimate slope only across
  comparable states of charge, with measured pack current. A sum of motor currents
  is not a pack-current measurement. Test residuals before adding dynamic terms.
- Energy balance gives Cth dT/dt = I²R − (T−Tambient)/Rth. Cth is J/K, R is Ω,
  Rth is K/W and T is temperature. Under constant parameters, zero-current cooling
  would decay with time constant Cth Rth seconds. None of those parameters or
  the relevant winding temperature is identified. Never use this proposal to clear cooldown.
