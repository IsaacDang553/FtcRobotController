V9.0 — OFFLINE SPIN-UP ANALYSIS
No robot installation or motor commands. Preserve V8.6 / V8.9 hardware code unchanged.

Run: python spinup_analysis.py encoder_observation_data.zip
Dependencies: Python 3, numpy, scipy, pandas.
Input: two completed V8.9 encoder-observation CSVs from LabExport-79013925.zip.
Output: spinup_results.csv and printed cross-validation errors (see analysis_output.txt).

Method: fit a first-order positive-speed plant independently to each trial's raw
velocity using robust nonlinear least squares. Effective applied voltage is an
approximation: logged previous duty times current measured battery voltage.
The sample-to-sample model assumes piecewise constant voltage. Compare the V8.6
PI policy (continuous noiseless speed plus exponential filter, integral-zone,
anti-windup, voltage ramp) against an optimistic max-voltage envelope using the
same measured battery trace, 6 V/s upward slew, 6.65 V and 56% command limits.
This is an offline counterfactual for crossing 2190 RPM only, NOT a safe motor
policy, RPM guard implementation, readiness gate, or recommendation to operate
at maximum power indefinitely. Do not deploy it. The actual voltage/current
trace would change under a different policy; current, heat, mechanical dynamics,
measurement quantization and guard trips are not simulated. Fit parameters are
local and not uniquely identifiable as physical constants from two similar runs.
No independent tachometer. Model estimates of differences below the 50 ms
sample cadence are not resolvable experimental improvements.

Result: simulated envelope and baseline threshold crossing times differ by less
than one sample period for both local fitted plants. Existing PI is already
near its permitted command ceiling for most of spin-up. Do not change gains or
raise power ceilings on this evidence. Future optimization may include starting
spin-up earlier in autonomous, simultaneous drivetrain testing after hardware
verification, and loaded shooting tests when a ball is available.
