# From robot logs to an applied engineering course

[Notebook](CURRENT_STATE.md) · [Earlier syllabus](../LEARNING_ROADMAP.md)

Proposed sequence. For each exercise submit a derivation with units, a reproducible
calculation, a prediction made before inspection of held-out data, and a short
explanation of what the evidence cannot establish.

| Module | Project exercise | Deliverable |
|---|---|---|
| 1. Scientific computing | Verify the [archive](audit.py), parse CSV schemas and distinguish a session from its sidecars. | Reproduce counts and explain missingness. |
| 2. Calculus and numerics | Contrast finite differences of quantized RPM with integrated changes at irregular times. | Derive sensitivity to timestamp error. |
| 3. Differential equations | Derive the [first-order recurrence](MATHEMATICAL_MODELS.md) and exponential filter. | Compare exact steps and Euler on FlywheelID. |
| 4. Probability and statistics | Compare pooled and session-weighted error and resample whole sessions. | Explain why seven trials cannot certify reliability. |
| 5. Electrical physics | Derive voltage compensation, saturation and energy use. | Identify missing measurements for pack and thermal predictions. |
| 6. Feedback | Trace proportional, integral, anti-windup and slew terms in HomeLabVoltageController. | Predict saturation and compare with synthetic controller checks. |
| 7. Classical mechanics | Derive rotational work and angular momentum balances. | Identify which parameters are confounded by missing contact data. |
| 8. Linear algebra and robotics | Rotate body increments into field coordinates. Form a least-squares offset problem using PoseCal. | Analyze rank and ground-truth requirements. |
| 9. Computer vision | Derive perspective projection and rigid camera transforms. | Design reprojection and pose validation with held-out views. |
| 10. Optimization | Compare route choices under uncertain travel time and outcome probability. | Simulate a policy against a fixed baseline. |
| 11. Software engineering | Replay fault injection, trace state transitions and inspect telemetry cost. | Write a regression test and justify a simple operator interface. |
| Capstone | Evaluate one [future proposal](FUTURE_RESEARCH.md) against a frozen baseline. | Publish assumptions, code revision, data hash, failure cases and evidence grade. |

Existing archives support descriptive and replay exercises. Vision, temperature,
contact dynamics and independent position accuracy require further data. Label any
synthetic teaching data explicitly and keep it outside the canonical collection.
