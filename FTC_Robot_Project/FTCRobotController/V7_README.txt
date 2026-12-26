V7.0 — measured drivetrain model + flywheel stabilization laboratory
===============================================================
Install over FTC_V6_8_Complete_Update + V6_8_2_Guided_Lab.
Back up TeamCode and all robot CSVs first. Merge TeamCode/src/... into the
project, replacing only the files supplied here. Do not replace the entire
TeamCode module. Build and deploy with Android Studio.

NEW: CalibratedDynamics.java, advanced/FlywheelStabilityLab.java.
REPLACE: AdaptiveTranslation.java, OdometryMotion.java, OdometryBlocks.java,
RobotLaboratory.java, LabGuide.java.
No changes to motor mapping, Pinpoint offsets, shooter competition control,
legacy joined/rounded sequences, or safety watchdog. V7 directional power
floors replace V6.2 floors in individual Blocks translations; dynamic braking
is applied to individual Blocks moves and turns at requested power <= 0.35.
Higher requested powers keep the prior brake margin logic. Final acceptance
criteria and trim stages are unchanged. No new Blocks required.

Data basis (LabExport-76372028.zip):
- Breakaway median peak wheel commands for angles 0/45/90/135/180/225/270/315:
  14/19.8/18/19.8/12/18.4/17/19.8 percent. The new floors at 12.5 V are
  19/24/21/24/17/23/21/24 percent: rounded conservative engineering values
  informed by the higher observed voltage-normalized breakaway values, not
  fitted physical friction coefficients or guarantees of motion.
- Translation cut-to-settled displacement fits: 0 deg (18 trials),
  d=0.05512468*v+0.00072064*v^2, training RMSE 0.051 in;
  90 deg (12 trials), d=0.02588516*v+0.00202924*v^2, RMSE 0.035 in.
- Rotation cut-to-settled fits: CW (12 trials),
  d=0.00851509*w+0.00025552*w^2, RMSE 0.165 deg;
  CCW (12 trials), d=0.01242382*w+0.00020185*w^2, RMSE 0.206 deg.
- These regressions use the last active sample velocity and the difference
  between cut and final pose, with nonnegative coefficients. They include
  mixed voltage sessions, are not out-of-sample validation, and depend on
  odometry, not independent physical measurements. The cut sample occurs
  after zero command, so a small provisional polling allowance is added.
- Measured speeds are capped at observed ranges in brake-distance formulas;
  unmeasured translation directions use the larger of the two brake models.
  The 0.12-in / 0.20-deg biases, 30-ms / 20-ms delay allowances and 2-in /
  3-deg cutoff limits are design choices to validate, not measured constants.
- A public pulseSpeed(power,leftStrafe) lookup is included for future route
  planning (forward/left, high battery voltage, 14–32% only). Not a time
  estimator or full feedforward velocity controller. Returns NaN outside
  measured power range. No claims about maximum speed or high-power motion.

VALIDATION: 6 translation + 4 turn trials
-----------------------------------------
Remove balls and maintain at least 36 in clear space all around. Keep people
away. Stop for unexpected movement; release RB or press BACK. Verify robot
position with tape if possible. Start V6.8 - Robot Laboratory, then press LB
in idle menu to enter MANUAL mode. D-pad L/R selects mode, up/down adjusts
power by 2%, A changes angle by 45 deg, B reverses turn direction.
1) ENDPOINT_12IN, 32%, 0 deg, 3 trials. Hold RB to finish, release, X to menu.
   Reposition only when safe; do not manually push during powered tests.
2) ENDPOINT_12IN, 32%, 90 deg, 3 trials.
3) TURN_ENDPOINT_90 (new manual mode), 30%, +1, 2 trials; B changes sign,
   -1, 2 trials. Angle setting irrelevant. Do NOT attempt this close to walls.
   This mode uses a 100-deg estimated turn cutoff, 3-in center drift cutoff,
   8-sec time limit and normal operator/voltage safety checks.
4) Save physical endpoint distances and angles if available, including any
   aborted trial. New RobotLab CSVs have controller_version=V7.0. Older
   results remain untouched; guide counts are historical, not V7 validation.
5) After these pass, try the original V6 field-coordinate triangular route
   (initialize once, forward 12, turnTo 90, forward 12, driveTo 0,0, turnTo 0).
   Check boolean results before each movement; stop on false.

FLYWHEEL: V7 - Flywheel Stability Lab
------------------------------------
Unloaded tests only. Remove balls; secure the launcher, stay clear, and wait
until the wheel has stopped before another trial. No feeder or drive command.
A cycles profile. Y confirms unloaded, hold RB to run, release RB/BACK to
stop. Each test is at 2250 RPM for up to 6.5 sec, or ends earlier on an
existing shooter fault, invalid/low voltage or 3000 RPM overspeed guard.
Motor power is cut in finally; wheel may continue coasting.
NATIVE_STEP: native Hub velocity loop, no assist or trim (3 repeats).
NATIVE_RAMP: native loop with 1500 RPM/s setpoint ramp (3 repeats).
TRIM_NO_ASSIST: existing bounded velocity trim without startup assist
(3 repeats, if necessary after comparing first two profiles).
Logs actual RPM, commanded RPM, ready status, voltage, current, profile, time.
Do not change competition shooter until results are reviewed. The earlier
combined drive test remains unchanged; do not repeat it until diagnosis.
When all done, return to Robot Laboratory idle menu and click R3. Export now
includes FlywheelLab CSVs as well as RobotLab and CameraLab files. Retrieve
newest LabExport ZIP from /sdcard/FIRST/data. Send the whole ZIP and physical
measurements. Existing CSVs are preserved.

VALIDATION LIMITS
-----------------
Java compatibility compilation against archived FTC SDK + Android JAR,
using temporary project and Road Runner interface stubs, passed. 30,671
numerical assertions (mostly exhaustive range/monotonicity checks), and
31 guide/export assertions passed. No full Gradle build, hardware simulation
or physical robot tests were performed. These are provisional calibrated
models; use low power and compare measured results before competition.
