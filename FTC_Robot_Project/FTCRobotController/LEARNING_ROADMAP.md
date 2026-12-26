# Post-competition robotics mathematics course

Requested by the lead programmer: after experimentation and competition, revisit the project from first principles and understand why each model and algorithm works. Use actual historical CSVs and Java versions, not just abstract examples.

## Suggested sequence

1. **Sensors and physical units:** encoders, ticks per revolution, angular velocity, IMU yaw, sampling, quantization, noise and latency.
2. **Rigid-body geometry:** coordinate frames, rotation matrices, body/field transformations, odometry pod offsets, SE(2), exponential maps and numerical pose integration.
3. **Mecanum kinematics and dynamics:** wheel mixing, inverse kinematics, friction versus traction, breakaway duty, voltage, acceleration and braking.
4. **Experimental design and statistics:** repeated trials, bias versus variance, independent ground truth, regression, robust loss, uncertainty, held-out trials and cross-validation.
5. **Differential equations and system identification:** derive first-order flywheel dynamics, fit gain, time constants and resistance voltage from input-output experiments; discuss identifiability and model mismatch.
6. **Feedback control:** proportional/integral/derivative terms, feedforward, pole placement, stability, saturation, anti-windup, integral zones, filters, slew limits, readiness and sampled-data effects. Compare V8.2 and V8.3 at 1500 RPM from actual logs.
7. **Optimal control and estimation:** reference shaping, constrained optimization, disturbance observers, gain scheduling, covariance, Kalman filtering and sensor fusion. These are planned study topics, not claims that they are all implemented.
8. **Navigation and strategy:** graph search, time-dependent costs, collision constraints, probabilistic shot scoring and deadline-aware planning.
9. **Software engineering:** interfaces, shared state, OpMode lifecycle, logging, safety checks, reproducibility, test design, versioning and usability.

## Preserve now

Keep dated copies of original and updated TeamCode, every exported ZIP (including failed trials), physical ground-truth notes, battery and surface conditions, fitted-model scripts and validation outputs. Maintain a changelog. V8.3 is a validated unloaded baseline at 1500 and 1800 RPM; V8.4 is an experimental extension, not a competition shooter.

For each lesson: derive the mathematics, reproduce the fit using Python, connect each equation to Java, predict an experiment, compare with actual data, and explain the assumptions and limits. The objective is independent understanding and the ability to design the next controller yourself.
